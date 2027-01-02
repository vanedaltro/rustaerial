//! The hover example, and policies that need no learning.

// Each test program uses only some of it.
#![allow(dead_code)]

use rustaerial_env::{
    BatchOptions, EnvBatch, EnvError, Registry, ResetMode, Task, TermSpec, Value,
};
use rustaerial_format::Loader;
use rustaerial_math::{Random, Real};
use rustaerial_model::ModelBuilder;

pub const EXAMPLES: &str = concat!(env!("CARGO_MANIFEST_DIR"), "/../../examples");

pub fn hover() -> Task {
    let text = std::fs::read_to_string(format!("{EXAMPLES}/hover.toml")).unwrap();
    Task::from_toml(&text).unwrap()
}

/// How far from the target an episode of [`short_hover`] ends. Some begin beyond that.
pub const SHORT_DISTANCE: f64 = 0.6;

/// The same with episodes so short that both an end and the time limit happen often.
/// With all that the model can do: forces of contact, and sensors, whose noise is random too.
pub fn short_hover() -> Task {
    let mut task = hover();
    task.time_limit = 0.3;
    (task.contact, task.sensors) = (None, true);
    task.ends.truncate(1);
    let distance = SHORT_DISTANCE.into();
    task.ends[0].settings.insert("distance".into(), distance);
    task
}

pub fn quadrotor() -> ModelBuilder {
    Loader::new().load_file(format!("{EXAMPLES}/quadrotor.xml")).unwrap().builder
}

pub fn hexarotor() -> ModelBuilder {
    Loader::new().load_file(format!("{EXAMPLES}/hexarotor.xml")).unwrap().builder
}

/// A model from its text, which can use the files of the examples.
pub fn vehicle(text: &str) -> ModelBuilder {
    Loader::new().load_text(text, &format!("{EXAMPLES}/vehicle.xml")).unwrap().builder
}

/// Two quadrotors in one world, a metre apart, with the names `left_chassis` and
/// `right_chassis`.
pub fn pair() -> ModelBuilder {
    let text = r#"<mujoco>
      <option timestep="0.002"/>
      <asset><model name="drone" file="quadrotor.xml"/></asset>
      <worldbody>
        <frame pos="0 0.5 0"><attach model="drone" body="chassis" prefix="left_"/></frame>
        <frame pos="0 -0.5 0"><attach model="drone" body="chassis" prefix="right_"/></frame>
      </worldbody>
    </mujoco>"#;
    Loader::new().load_text(text, &format!("{EXAMPLES}/pair.xml")).unwrap().builder
}

pub fn options(envs: usize, threads: usize, reset: ResetMode) -> BatchOptions {
    BatchOptions { envs, threads: Some(threads), seed: 5, reset }
}

pub fn batch<T: Real>(task: &Task, options: &BatchOptions) -> Result<EnvBatch<T>, EnvError> {
    EnvBatch::new(task, &quadrotor(), options, Registry::default())
}

/// Random actions that depend only on the environment and the number of the call.
pub fn act<T: Real>(batch: &mut EnvBatch<T>, call: u64) {
    let envs = batch.envs();
    let actions = batch.actions_mut();
    let width = actions.len() / envs;
    for (env, actions) in actions.chunks_mut(width).enumerate() {
        let mut random = Random::new(9, u32::try_from(env).unwrap(), call, 0);
        for action in actions {
            *action = random.uniform::<T>() - T::from_f64(0.75);
        }
    }
}

/// All results of a call as bits, so that also signs and NaN would be compared.
pub fn results<T: Real>(batch: &EnvBatch<T>) -> Vec<u64> {
    let numbers = [
        batch.observations(),
        batch.final_observations(),
        batch.rewards(),
        batch.term_rewards(),
        batch.returns(),
        batch.final_returns(),
        batch.final_term_returns(),
        batch.commands(),
    ];
    let numbers = numbers.into_iter().flatten().map(|number| number.to_f64().to_bits());
    let flags = [batch.ended(), batch.timed_out(), batch.started(), batch.term_ends()];
    let flags = flags.into_iter().flatten().map(|flag| u64::from(*flag));
    let counts = [batch.reasons(), batch.actions_made(), batch.final_lengths()];
    let counts = counts.into_iter().flatten().map(|count| u64::from(*count));
    numbers.chain(flags).chain(counts).chain(batch.episodes().iter().copied()).collect()
}

/// Every term of this kind that the quadrotor can have.
pub fn everything() -> Vec<TermSpec> {
    let factor = [0.9, 1.1];
    vec![
        TermSpec::new("start_position"),
        TermSpec::new("start_attitude").with("heading", [-3.0, 3.0]),
        TermSpec::new("start_motion"),
        TermSpec::new("mass"),
        TermSpec::new("inertia"),
        TermSpec::new("center_of_mass"),
        TermSpec::new("motor").with("speed_constant", factor).with("resistance", factor),
        TermSpec::new("battery")
            .with("capacity", factor)
            .with("voltage", factor)
            .with("resistance", factor),
        TermSpec::new("air"),
        TermSpec::new("wind"),
        TermSpec::new("turbulence").with("severity", [1.0, 6.0]),
        TermSpec::new("gust").with("time", [0.0, 0.2]).with("rise", [0.01, 0.1]),
        TermSpec::new("weather"),
        TermSpec::new("sensor_bias").with("sensor", "gyro"),
        TermSpec::new("action_delay"),
        TermSpec::new("rotor_failure").with("chance", 0.5).with("time", [0.0, 0.2]),
    ]
}

/// Every kind of term that needs memory or works before each step.
pub fn full() -> Task {
    let mut task = short_hover();
    task.random = everything();
    task.action = TermSpec::new("position");
    let gates = vec![Value::from([3.0, 0.0, 1.0, 0.0])];
    task.commands.extend([
        TermSpec::new("trajectory"),
        TermSpec::new("landing"),
        TermSpec::new("gates").with("gates", Value::List(gates)),
    ]);
    task.observations.extend([
        TermSpec::new("last_action").with("history", 5.0),
        TermSpec::new("targets_ahead"),
        TermSpec::new("gates"),
        TermSpec::new("sensor").with("sensor", "accel").with("history", 2.0),
        TermSpec::new("touching"),
    ]);
    task.ends.push(TermSpec::new("touching"));
    task
}

#[allow(clippy::cast_precision_loss, reason = "there are few")]
pub fn average(numbers: &[f64]) -> f64 {
    numbers.iter().sum::<f64>() / numbers.len() as f64
}
