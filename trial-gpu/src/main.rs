//! The commands of the trial. `trial-gpu all --out result.json` makes every measurement.

use std::fs;

use rustaerial::model::Integrator;
use serde_json::{Map, Value, json};
use trial_gpu::gpu::{Choice, Gpu, adapters, describe};
use trial_gpu::{Fault, compare, machine, models, probe, quadrotor, speed, tree_check};
use wgpu::Limits;

const HELP: &str = "\
Measures whether WebGPU is fast and accurate enough for rustaerial.

trial-gpu <command> [options]

Commands
  adapters   the GPUs of this machine, with their limits
  probe      a minimal kernel: limits, waiting, arithmetic
  verify     every part of the quadcopter, and flights of 1 s, against the CPU
  settings   layouts, work groups and rhythms of steps
  speed      1 to 65,536 copies against all CPU cores
  tree-verify, tree-settings, tree-speed
             the same for a drone with two arms, a tree of ten bodies
  tree-accuracy
             how its accuracy depends on the speed and the masses of the arms
  cpu        the fastest settings of the CPU; needs no GPU
  all        all of the above, for the report

Options
  --backend <metal|vulkan|dx12>
  --adapter <part of the name>
  --copies <number>   only this many, for verify, settings and speed
  --rounds <number>   repetitions of a measurement
  --out <file>        write the result there instead of to the screen
";

struct Options {
    command: String,
    choice: Choice,
    copies: Option<usize>,
    rounds: usize,
    out: Option<String>,
}

fn options() -> Result<Options, Fault> {
    let mut arguments = std::env::args().skip(1);
    let command = arguments.next().unwrap_or_else(|| "help".into());
    let mut options =
        Options { command, choice: Choice::default(), copies: None, rounds: 9, out: None };
    while let Some(name) = arguments.next() {
        let value = arguments.next().ok_or(format!("{name} needs a value"))?;
        match name.as_str() {
            "--backend" => options.choice.backend = Some(value),
            "--adapter" => options.choice.name = Some(value),
            "--copies" => options.copies = Some(value.parse::<usize>()?.max(1)),
            "--rounds" => options.rounds = value.parse::<usize>()?.max(1),
            "--out" => options.out = Some(value),
            _ => return Err(format!("unknown option {name}\n\n{HELP}").into()),
        }
    }
    Ok(options)
}

fn main() -> Result<(), Fault> {
    let options = options()?;
    let copies = |usual: usize| options.copies.unwrap_or(usual);
    let mut result = Map::new();
    result.insert("machine".into(), machine::describe());
    if options.command == "adapters" {
        let found = adapters(&options.choice)?;
        result.insert("adapters".into(), found.iter().map(describe).collect());
        return finish(&options, result);
    }
    // The default limits are those that every implementation of WebGPU has. All kernels do with
    // them, so nothing more is asked for.
    let limits = Limits::defaults();
    type Part = fn(&Gpu, &dyn Fn(usize) -> usize, &Options) -> Result<Value, Fault>;
    let parts: &[(&str, Part)] = &[
        ("probe", |gpu, _, _| probe::run(gpu)),
        ("verify", |gpu, copies, _| compare::quadrotor(gpu, copies(4096))),
        ("cpu", |_, copies, options| speed::cpu(copies(16384), options.rounds)),
        ("settings", |gpu, copies, options| {
            let builder = models::quadrotor(Integrator::Euler)?;
            speed::settings(gpu, &builder, quadrotor::kernel, copies(16384), options.rounds)
        }),
        ("speed", |gpu, _, options| {
            let usual = [1, 16, 256, 1024, 4096, 16384, 65536];
            let copies = options.copies.map_or(usual.to_vec(), |copies| vec![copies]);
            speed::quadrotor(gpu, &copies, options.rounds)
        }),
        ("tree-verify", |gpu, copies, _| tree_check::verify(gpu, copies(4096))),
        ("tree-accuracy", |gpu, copies, _| tree_check::accuracy(gpu, copies(1024))),
        ("tree-settings", |gpu, copies, options| {
            let copies = copies(16384);
            let settings = tree_check::settings(gpu, copies, options.rounds)?;
            let sizes = tree_check::sizes(gpu, copies, options.rounds)?;
            Ok(json!({ "settings": settings, "sizes": sizes }))
        }),
        ("tree-speed", |gpu, _, options| {
            let usual = [1, 16, 256, 1024, 4096, 16384, 65536];
            let copies = options.copies.map_or(usual.to_vec(), |copies| vec![copies]);
            // A step takes the CPU three times as long as one of the quadcopter.
            tree_check::speed(gpu, &copies, options.rounds.min(5))
        }),
    ];
    let chosen: Vec<_> =
        parts.iter().filter(|(name, _)| ["all", *name].contains(&&*options.command)).collect();
    if chosen.is_empty() {
        println!("{HELP}");
        return Ok(());
    }
    // Alone it must not open a GPU, which the machine may not have.
    if options.command == "cpu" {
        result.insert("cpu".into(), speed::cpu(copies(16384), options.rounds)?);
        return finish(&options, result);
    }
    let gpu = Gpu::open(&options.choice, limits)?;
    result.insert("gpu".into(), gpu.describe());
    for (name, part) in chosen {
        eprintln!("{name} ...");
        let value = part(&gpu, &copies, &options)?;
        result.insert((*name).into(), json!({ "result": value, "load": machine::load() }));
        // What was measured stays if a later part fails.
        if options.out.is_some() {
            finish(&options, result.clone())?;
        }
    }
    if options.out.is_none() {
        finish(&options, result)?;
    }
    Ok(())
}

fn finish(options: &Options, result: Map<String, Value>) -> Result<(), Fault> {
    let text = serde_json::to_string_pretty(&Value::from(result))?;
    match &options.out {
        Some(path) => fs::write(path, text + "\n")?,
        None => println!("{text}"),
    }
    Ok(())
}
