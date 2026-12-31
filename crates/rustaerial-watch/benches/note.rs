//! What it costs a training to be watched: the time of `Broadcast::note` beside that of a step.
//!
//! `cargo bench -p rustaerial-watch`

use std::path::Path;
use std::time::{Duration, Instant};

use rustaerial_env::{BatchOptions, EnvBatch, Registry, Task};
use rustaerial_format::load_file;
use rustaerial_watch::{Broadcast, Folder, Options, Watcher};

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let examples = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../examples");
    let task = Task::from_toml(&std::fs::read_to_string(examples.join("hover.toml"))?)?;
    let path = examples.join(&task.model);
    let model = load_file(&path)?.builder;
    let place = tempfile::tempdir()?;
    println!("envs  watchers  step [us]  note [us]  share");
    for envs in [1, 64, 1024, 4096] {
        for watchers in [0, 1, 8] {
            let options = BatchOptions { envs, threads: Some(1), ..BatchOptions::default() };
            let mut batch = EnvBatch::<f32>::new(&task, &model, &options, Registry::default())?;
            let folder = Some(Folder::at(place.path().join("t")));
            let mut broadcast = Broadcast::open(Options { folder, ..Options::default() })?;
            broadcast.show(&batch, Some(&path));
            let mut there = Vec::new();
            for env in 0..watchers {
                let watcher = Watcher::attach(broadcast.path(), || {})?;
                watcher.watch(Some(env % envs));
                there.push(watcher);
            }
            let begin = Instant::now();
            let (mut steps, mut stepping, mut noting) = (0_u32, Duration::ZERO, Duration::ZERO);
            while begin.elapsed() < Duration::from_secs(1) {
                let first = Instant::now();
                batch.step()?;
                let second = Instant::now();
                broadcast.note(&batch);
                noting += second.elapsed();
                stepping += second - first;
                steps += 1;
            }
            let mean = |time: Duration| time.as_secs_f64() * 1e6 / f64::from(steps);
            let share = 100.0 * noting.as_secs_f64() / stepping.as_secs_f64();
            let (step, note) = (mean(stepping), mean(noting));
            println!("{envs:4}  {watchers:8}  {step:9.2}  {note:9.3}  {share:.2} %");
        }
    }
    Ok(())
}
