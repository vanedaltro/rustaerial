//! Loads damaged files for as long as it is told, and stops at the first that
//! makes the reader fail.
//!
//! ```sh
//! cargo run -p rustaerial-format --example fuzz -- --minutes 60 --jobs 4 --seed 1
//! ```
//!
//! A failure is a panic, more than ten seconds, or more than 2 GiB of memory. Then
//! it prints the seed and the number of the input, and keeps its files. This tries
//! one of them again:
//!
//! ```sh
//! cargo run -p rustaerial-format --example fuzz -- --seed 1 --input 1234
//! ```
//!
//! The development profile is on purpose: it also finds overflowing numbers.

// A global allocator needs unsafe code; this one only counts and passes on.
#![allow(unsafe_code)]

#[path = "../tests/fuzz/mod.rs"]
mod fuzz;

use std::alloc::{GlobalAlloc, Layout, System};
use std::error::Error;
use std::fs;
use std::io::{BufRead as _, BufReader, Write as _};
use std::path::Path;
use std::process::{Child, Command, ExitCode, Stdio};
use std::sync::atomic::{AtomicU64, AtomicUsize, Ordering};
use std::time::{Duration, Instant};

use fuzz::Corpus;

const MOST_MEMORY: usize = 2 << 30;
const MOST_TIME: Duration = Duration::from_secs(10);

struct Counter;

static MEMORY: AtomicUsize = AtomicUsize::new(0);

// SAFETY: every call goes to the system allocator unchanged, or fails, which the
// caller must expect. `realloc` uses these two.
unsafe impl GlobalAlloc for Counter {
    unsafe fn alloc(&self, layout: Layout) -> *mut u8 {
        let before = MEMORY.fetch_add(layout.size(), Ordering::Relaxed);
        if before.saturating_add(layout.size()) > MOST_MEMORY {
            // Rust then ends the program with a message.
            return std::ptr::null_mut();
        }
        // SAFETY: the caller keeps the rules of `alloc`.
        unsafe { System.alloc(layout) }
    }

    unsafe fn dealloc(&self, pointer: *mut u8, layout: Layout) {
        MEMORY.fetch_sub(layout.size(), Ordering::Relaxed);
        // SAFETY: the caller keeps the rules of `dealloc`.
        unsafe { System.dealloc(pointer, layout) }
    }
}

#[global_allocator]
static COUNTER: Counter = Counter;

#[derive(Clone, Copy)]
struct Settings {
    seed: u64,
    minutes: f64,
    jobs: u64,
    /// Only this input.
    input: Option<u64>,
    /// Set for the processes that load files: which part of the inputs is theirs.
    part: Option<u64>,
}

fn main() -> Result<ExitCode, Box<dyn Error>> {
    let mut settings = Settings { seed: 1, minutes: 1.0, jobs: 1, input: None, part: None };
    let mut arguments = std::env::args().skip(1);
    while let Some(name) = arguments.next() {
        let value = arguments.next().ok_or("every option needs a value")?;
        match name.as_str() {
            "--seed" => settings.seed = value.parse()?,
            "--minutes" => settings.minutes = value.parse()?,
            "--jobs" => settings.jobs = value.parse::<u64>()?.max(1),
            "--input" => settings.input = Some(value.parse()?),
            "--part" => settings.part = Some(value.parse()?),
            _ => return Err(format!("unknown option {name}").into()),
        }
    }
    if let Some(part) = settings.part {
        load(settings, part)?;
        return Ok(ExitCode::SUCCESS);
    }
    let start = Instant::now();
    let children: Result<Vec<_>, _> = (0..settings.jobs).map(|part| run(settings, part)).collect();
    let mut count = 0;
    let mut is_good = true;
    // One thread for each, so that a failure is shown when it happens.
    let results = std::thread::scope(|scope| {
        let children = children?;
        let waiting: Vec<_> =
            children.into_iter().map(|child| scope.spawn(move || wait(child, settings))).collect();
        waiting.into_iter().map(|one| one.join().map_err(|_| "a thread failed".into())).collect()
    });
    let results: Result<Vec<_>, Box<dyn Error>> = results;
    for result in results? {
        let (loaded, passed) = result?;
        count += loaded;
        is_good &= passed;
    }
    println!("seed {}: {count} inputs in {:.0?}", settings.seed, start.elapsed());
    Ok(if is_good { ExitCode::SUCCESS } else { ExitCode::FAILURE })
}

/// Starts a process that loads a part of the inputs. Another process, because
/// nothing can catch the end of the stack or of the memory.
fn run(settings: Settings, part: u64) -> std::io::Result<Child> {
    let mut command = Command::new(std::env::current_exe()?);
    for (name, value) in [
        ("--seed", settings.seed.to_string()),
        ("--minutes", settings.minutes.to_string()),
        ("--jobs", settings.jobs.to_string()),
        ("--part", part.to_string()),
    ] {
        command.args([name, &value]);
    }
    if let Some(input) = settings.input {
        command.args(["--input", &input.to_string()]);
    }
    command.stdout(Stdio::piped()).spawn()
}

/// Returns how many inputs a process loaded, and whether all were good.
fn wait(mut child: Child, settings: Settings) -> Result<(u64, bool), String> {
    let output = child.stdout.take().ok_or("no output")?;
    let mut last = None;
    let mut count = 0;
    for line in BufReader::new(output).lines() {
        last = line.map_err(|error| error.to_string())?.parse().ok();
        count += 1;
    }
    let status = child.wait().map_err(|error| error.to_string())?;
    if status.success() {
        return Ok((count, true));
    }
    let number: u64 = last.ok_or("a process failed before the first input")?;
    let input = Corpus::read().input(settings.seed, number);
    let folder = format!("target/fuzz/{}-{number}", settings.seed);
    for (name, content) in &input.files {
        let path = Path::new(&folder).join(name);
        let result = fs::create_dir_all(path.parent().unwrap_or(&path))
            .and_then(|()| fs::write(&path, content));
        result.map_err(|error| format!("{}: {error}", path.display()))?;
    }
    println!(
        "FAILED: seed {}, input {number} ({status})\n{}The model is {folder}/{}",
        settings.seed, input.story, input.main
    );
    Ok((count, false))
}

/// Loads every input of one part. Prints its number before.
fn load(settings: Settings, part: u64) -> Result<(), Box<dyn Error>> {
    static STARTED: AtomicU64 = AtomicU64::new(0);

    let corpus = Corpus::read();
    let start = Instant::now();
    let milliseconds = move || u64::try_from(start.elapsed().as_millis()).unwrap_or(u64::MAX);
    std::thread::spawn(move || {
        loop {
            std::thread::sleep(Duration::from_millis(200));
            let time = milliseconds().saturating_sub(STARTED.load(Ordering::Relaxed));
            if u128::from(time) > MOST_TIME.as_millis() {
                eprintln!("an input takes more than {MOST_TIME:?}");
                std::process::exit(1);
            }
        }
    });
    let mut output = std::io::stdout().lock();
    let mut number = settings.input.unwrap_or(part);
    while start.elapsed().as_secs_f64() < settings.minutes * 60.0 {
        STARTED.store(milliseconds(), Ordering::Relaxed);
        writeln!(output, "{number}")?;
        corpus.input(settings.seed, number).check();
        if settings.input.is_some() {
            break;
        }
        number += settings.jobs;
    }
    Ok(())
}
