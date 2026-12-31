//! `run`.

use std::ops::ControlFlow;

use rustaerial_session::{
    ContactInfo, CopyFailure, Length, RecordRate, RunEnd, RunSummary, Session, Speed, TableRequest,
    TouchInfo,
};
use schemars::JsonSchema;
use serde::{Deserialize, Serialize};

use super::{Shown, check_paths, with_gone};
use crate::answer::{Answer, Refusal};
use crate::state::RunResult;
use crate::work::{Call, Why};

pub const RUN: &str = "\
Simulate a loaded model. It goes on from where the model is, so a second run continues the first; \
from_start begins again. The answer has the state at the end, what touched, and the name of the \
result, such as result-1, with which read_result shows curves and save_result writes a file. It \
writes no file itself. A run that takes too long stops, and its answer says that it is \
incomplete.";

/// How long a run is if nobody says it, as for the command line.
const SECONDS: f64 = 5.0;
/// More contacts than this are only counted.
const MOST_CONTACTS: usize = 10;

#[derive(Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct RunArguments {
    /// The name that `load_model` gave, such as model-1.
    model: String,
    /// How long to fly, in seconds of simulated time. 5 without it.
    #[serde(default)]
    seconds: Option<f64>,
    /// How many steps to make, instead of `seconds`.
    #[serde(default)]
    steps: Option<u64>,
    /// Whether the model goes back to its start first. Changed values stay changed.
    #[serde(default)]
    from_start: bool,
    /// The values to keep curves of, as paths or patterns, such as "body/chassis/position" or
    /// "rotor/*/speed". A path also chooses everything below it: "sensor/gyro" has many curves,
    /// and "sensor/gyro/value" only those of the reading. Without it: how everything moves,
    /// controls, rotors, batteries and sensors.
    #[serde(default)]
    values: Vec<String>,
    /// Rows of the curves per second of simulated time, in Hz. Without it 100, or the nearest
    /// that fits the steps, and fewer for a long run.
    #[serde(default)]
    rate_hz: Option<f64>,
}

/// What happened, with units.
#[derive(Serialize)]
struct RunFacts {
    is_complete: bool,
    end: RunEnd,
    steps: u64,
    steps_left: u64,
    start_s: f64,
    end_s: f64,
    took_s: f64,
    copies: usize,
    failures: Vec<FailureFacts>,
    warnings: Vec<String>,
}

#[derive(Serialize)]
struct FailureFacts {
    copy: usize,
    time_s: f64,
    not_finite: String,
}

impl RunFacts {
    fn new(summary: RunSummary, start: f64) -> Self {
        let failure = |CopyFailure { copy, time, quantity }| FailureFacts {
            copy,
            time_s: time,
            not_finite: quantity,
        };
        Self {
            is_complete: summary.end == RunEnd::Completed,
            end: summary.end,
            steps: summary.steps,
            steps_left: summary.steps_left,
            start_s: start,
            end_s: summary.time,
            took_s: summary.wall_time,
            copies: summary.copies,
            failures: summary.failures.into_iter().map(failure).collect(),
            warnings: summary.warnings,
        }
    }
}

#[derive(Serialize)]
struct ContactFacts<'c> {
    bodies: &'c [String; 2],
    shapes: &'c [String; 2],
    distance_m: f64,
    position_m: [f64; 3],
    force_on_second_n: [f64; 3],
}

impl<'c> From<&'c ContactInfo> for ContactFacts<'c> {
    fn from(contact: &'c ContactInfo) -> Self {
        Self {
            bodies: &contact.bodies,
            shapes: &contact.shapes,
            distance_m: contact.distance,
            position_m: contact.position,
            force_on_second_n: contact.force,
        }
    }
}

pub fn run(call: &Call, arguments: RunArguments) -> Result<Answer, Refusal> {
    let length = match (arguments.seconds, arguments.steps) {
        (Some(_), Some(_)) => {
            return Err(Refusal::new("A run has either `seconds` or `steps`. Leave one out."));
        }
        (seconds, None) => Length::Seconds(seconds.unwrap_or(SECONDS)),
        (None, Some(steps)) => Length::Steps(steps),
    };
    check_paths(&arguments.values)?;
    let model = call.state.models.get(&arguments.model)?;
    let mut session = model.session()?;
    session.check_run(length, Speed::Fast)?;
    let table = TableRequest {
        values: arguments.values,
        rate: arguments.rate_hz.map(RecordRate::Hertz),
        length,
        memory: call.state.limits.result_bytes,
    };
    session.start_table_with(&table, &call.files())?;
    // After all that can be wrong with the request, so that a refusal leaves the model where it
    // is.
    if arguments.from_start
        && let Err(error) = session.reset()
    {
        // Otherwise the next run could not begin.
        session.finish_table()?;
        return Err(error.into());
    }
    let start = session.time();
    let mut watch = watch(call, &session, length);
    let summary = session.run_watched(length, Speed::Fast, &mut watch);
    // Also after an error, so that the next run can begin.
    let table = session.finish_table()?;
    let summary = summary?;
    if call.must_stop() == Some(Why::Cancelled) {
        return Err(Refusal::new("The call was cancelled."));
    }

    let words = in_words(call, &summary);
    let has_failed = !summary.failures.is_empty();
    let run = RunFacts::new(summary, start);
    let contacts = session.contacts(0)?;
    let touch = session.first_touch(0)?;
    let touch = touch.as_ref().map(|TouchInfo { bodies, shapes }| [bodies, shapes]);
    let state = session.present_state(0)?;
    let step = session.info().timestep;
    #[allow(clippy::cast_precision_loss, reason = "a run of 2^53 steps never ends")]
    let spacing = table.every_steps() as f64 * step;
    let answer = Answer::default()
        .with("run", &run)
        .with(
            "curves",
            &serde_json::json!({
                "count": table.columns().len() - 2,
                "rows": table.rows().len(),
                "row_every_s": spacing,
                "rows_were_given_up": table.is_thinned(),
            }),
        )
        .with("contacts_at_end", &contacts.len())
        .with(
            "contacts",
            &contacts.iter().take(MOST_CONTACTS).map(ContactFacts::from).collect::<Vec<_>>(),
        )
        .with("first_touch", &touch)
        .with("copy", &0);
    let given_up = if table.is_thinned() {
        format!(
            " The memory for curves was full, so rows were given up and there is one every \
             {spacing} s: with fewer `values` or a shorter run, all are kept."
        )
    } else {
        String::new()
    };
    let run = serde_json::to_value(run).unwrap_or_default();
    let (name, gone) = call.state.results.put(RunResult { table, run }, 0);
    let answer = with_gone(answer, &gone);
    let total = state.len();
    let state = state.into_iter().map(|own| Shown::new(own.info.path.clone(), &own.info, own.data));
    let more =
        "list_values shows the others with `path`, such as \"sensor\" or \"joint/*/position\"";
    let failed = if has_failed { " Copies failed: `failures` says when and why." } else { "" };
    let summary =
        format!("{words}{failed}{given_up} The result is {name}: read_result shows its curves.");
    Ok(answer.with_summary(summary).with_list("state_at_end", state, 0, total, more))
}

/// Tells how far the run is, and stops it when it has to.
fn watch<'c>(
    call: &'c Call,
    session: &Session,
    length: Length,
) -> impl FnMut(&Session) -> ControlFlow<()> + use<'c> {
    let start = session.time();
    let total = match length {
        Length::Seconds(seconds) => seconds,
        #[allow(clippy::cast_precision_loss, reason = "it is only shown")]
        Length::Steps(steps) => steps as f64 * session.info().timestep,
    };
    move |session| {
        let done = session.time() - start;
        call.progress(done, total, format!("{done:.3} of {total:.3} s are simulated"));
        match call.must_stop() {
            Some(_) => ControlFlow::Break(()),
            None => ControlFlow::Continue(()),
        }
    }
}

fn in_words(call: &Call, summary: &RunSummary) -> String {
    let RunSummary { end, steps_left, simulated_time, time, .. } = summary;
    match end {
        RunEnd::Completed => format!("The model flew for {simulated_time} s."),
        RunEnd::Paused => format!(
            "INCOMPLETE: the run was stopped after {} s of real time, the most for one call. The \
             model is now at {time} s, and {steps_left} steps are left. To go on, call run with \
             steps = {steps_left} and without from_start.",
            call.state.limits.call_time.as_secs_f64()
        ),
        RunEnd::Failed => {
            format!("INCOMPLETE: the simulation failed at {time} s, and no copy could go on.")
        }
    }
}
