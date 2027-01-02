//! The commands. Each calls the session layer and says what happened, once for people
//! and once for programs.

use rustaerial_live::{Mark, Marks, marks_now};
use rustaerial_session::{
    BenchRequest, ContactInfo, ConvertRequest, ConvertTarget, CopyFailure, ImportRequest,
    LaterChange, Length, LoadRequest, Problem, Reading, RecordRate, RecordRequest,
    RecordingSummary, RenderRequest, RenderSummary, RunSummary, Session, SessionError, SessionInfo,
    Speed, TouchInfo,
};
use serde::Serialize;

use crate::arguments::{Bench, Check, Command, Convert, Import, Inspect, Render, Run};
use crate::{End, analysis, text};

/// What a command has to say.
pub struct Answer {
    pub end: End,
    pub text: String,
    pub json: String,
    /// For standard error. JSON says the same in its own way.
    pub warnings: Vec<String>,
}

impl Answer {
    pub fn new(
        text: String,
        json: &impl Serialize,
        warnings: &[Problem],
    ) -> Result<Self, SessionError> {
        let warnings = warnings.iter().map(ToString::to_string).collect();
        Ok(Self { end: End::Success, text, json: to_json(json)?, warnings })
    }
}

pub fn to_json(content: &impl Serialize) -> Result<String, SessionError> {
    serde_json::to_string_pretty(content).map_err(|error| SessionError::Engine(error.to_string()))
}

pub fn execute(command: &Command) -> Result<Answer, SessionError> {
    match command {
        Command::Check(arguments) => check(arguments),
        Command::Run(arguments) => run(arguments),
        Command::Render(arguments) => render(arguments),
        Command::Convert(arguments) => convert(arguments),
        Command::Import(arguments) => import(arguments),
        Command::Inspect(arguments) => inspect(arguments),
        Command::Trim(arguments) => analysis::trim(arguments),
        Command::Linearize(arguments) => analysis::linearize(arguments),
        Command::Sweep(arguments) => analysis::sweep(arguments),
        Command::Bench(arguments) => bench(arguments),
        // It has no answer to print, so `main` runs it.
        Command::Tui(_) => Err(SessionError::Request("tui is not a command with an answer".into())),
        Command::Mcp(_) => Err(SessionError::Request("mcp is not a command with an answer".into())),
    }
}

/// The part of every answer that is about the model.
#[derive(Serialize)]
pub struct Loaded<'s> {
    model: SessionInfo,
    warnings: &'s [Problem],
}

impl<'s> From<&'s Session> for Loaded<'s> {
    fn from(session: &'s Session) -> Self {
        Self { model: session.info(), warnings: session.warnings() }
    }
}

fn check(arguments: &Check) -> Result<Answer, SessionError> {
    let request = LoadRequest { strict: arguments.strict, ..LoadRequest::file(&arguments.model) };
    let session = Session::load(&request)?;
    let answer = Loaded::from(&session);
    let text = text::check(&arguments.model, &answer.model, answer.warnings.len());
    Answer::new(text, &answer, answer.warnings)
}

/// The answer of `run`.
#[derive(Serialize)]
pub struct Flown<'s> {
    #[serde(flatten)]
    loaded: Loaded<'s>,
    pub summary: &'s RunSummary,
    /// Copy 0 at the end. A recording has the others.
    pub final_state: &'s [Reading],
    /// Where copy 0 touches something at the end.
    pub contacts: &'s [ContactInfo],
    /// What touched first in copy 0.
    pub first_touch: Option<&'s TouchInfo>,
    pub recording: Option<&'s RecordingSummary>,
}

fn later(texts: &[String]) -> Result<Vec<LaterChange>, SessionError> {
    texts.iter().map(|text| LaterChange::from_text(text)).collect()
}

fn run(arguments: &Run) -> Result<Answer, SessionError> {
    let mut session = Session::load(&LoadRequest {
        copies: arguments.copies,
        threads: arguments.threads,
        ..arguments.start.request()?
    })?;
    let length = arguments.steps.map_or(Length::Seconds(arguments.seconds), Length::Steps);
    let speed = arguments.speed.map_or(Speed::Fast, Speed::RealTime);
    let later = later(&arguments.at)?;
    // Before the recording, which can replace a file.
    session.check_scheduled(length, speed, &later)?;
    if let Some(path) = &arguments.record {
        session.start_recording(&RecordRequest {
            path: path.clone(),
            format: None,
            values: arguments.value.clone(),
            rate: match arguments.rate {
                Some(rate) => RecordRate::Hertz(rate),
                None => RecordRate::usual(session.info().timestep),
            },
            copies: None,
            overwrite: arguments.overwrite,
        })?;
    }
    let summary = session.run_scheduled(length, speed, &later)?;
    let recording = if session.is_recording() { Some(session.finish_recording()?) } else { None };

    let final_state = session.present_state(0)?;
    let contacts = session.contacts(0)?;
    let first_touch = session.first_touch(0)?;
    let answer = Flown {
        loaded: Loaded::from(&session),
        summary: &summary,
        final_state: &final_state,
        contacts: &contacts,
        first_touch: first_touch.as_ref(),
        recording: recording.as_ref(),
    };
    let text = text::run(&answer);
    let mut result = Answer::new(text, &answer, session.warnings())?;
    result.warnings.extend(summary.warnings.iter().map(|text| format!("warning: {text}")));
    if !summary.failures.is_empty() {
        result.end = End::Simulation;
    }
    Ok(result)
}

#[derive(Serialize)]
pub struct Drawn<'s> {
    #[serde(flatten)]
    loaded: Loaded<'s>,
    pub picture: &'s RenderSummary,
    /// How long the arrows are.
    #[serde(skip_serializing_if = "<[_]>::is_empty")]
    pub scales: &'s [String],
    /// If the simulation failed before, the picture shows the last valid state.
    pub failures: &'s [CopyFailure],
    pub time: f64,
}

fn render(arguments: &Render) -> Result<Answer, SessionError> {
    let mut session = Session::load(&arguments.start.request()?)?;
    let mut failures = Vec::new();
    let later = later(&arguments.at)?;
    // A run of no length is refused.
    if arguments.seconds != 0.0 || !later.is_empty() {
        let length = Length::Seconds(arguments.seconds);
        failures = session.run_scheduled(length, Speed::Fast, &later)?.failures;
    }
    let [width, height] = arguments.size;
    let request = RenderRequest {
        width,
        height,
        camera: arguments.camera.clone(),
        software: arguments.software,
        overwrite: arguments.overwrite,
        ..RenderRequest::file(&arguments.output)
    };
    let mut marks = Marks::default();
    for mark in arguments.show.iter().map(|shown| Mark::from(*shown)) {
        if !marks.has(mark) {
            marks.toggle(mark);
        }
    }
    let (picture, scales) = if marks == Marks::default() {
        (session.render(&request)?, Vec::new())
    } else {
        let (overlay, scales) = marks_now(&session, marks)?;
        (session.render_under(&request, &overlay)?, scales)
    };
    let answer = Drawn {
        loaded: Loaded::from(&session),
        picture: &picture,
        scales: &scales,
        failures: &failures,
        time: session.time(),
    };
    let text = text::render(&answer);
    let mut result = Answer::new(text, &answer, session.warnings())?;
    if !failures.is_empty() {
        result.end = End::Simulation;
    }
    result.warnings.extend(picture.warnings.iter().map(|text| format!("warning: {text}")));
    Ok(result)
}

fn convert(arguments: &Convert) -> Result<Answer, SessionError> {
    let target = match &arguments.output {
        Some(path) => ConvertTarget::File { path: path.clone(), overwrite: arguments.overwrite },
        None => ConvertTarget::InPlace,
    };
    let summary = rustaerial_session::convert(&ConvertRequest {
        model: arguments.model.clone(),
        form: arguments.to.into(),
        target,
        keyframe: arguments.keyframe.clone(),
    })?;
    Answer::new(text::convert(&arguments.model, &summary), &summary, &summary.warnings)
}

fn import(arguments: &Import) -> Result<Answer, SessionError> {
    let summary = rustaerial_session::import_cad(&ImportRequest {
        file: arguments.file.clone(),
        output: arguments.output.clone(),
        overwrite: arguments.overwrite,
        accept: arguments.accept,
        unit: arguments.unit,
        name: arguments.name.clone(),
        weighed: arguments.weighed,
        density: arguments.density,
        battery: arguments.battery,
        motor: arguments.motor,
    })?;
    Answer::new(text::import(&arguments.file, &summary), &summary, &summary.warnings)
}

#[derive(Serialize)]
struct Inspected<'s> {
    #[serde(flatten)]
    loaded: Loaded<'s>,
    /// The control value with which it hovers, if one for all actuators does that.
    hover_control: Option<f64>,
    values: &'s [Reading],
}

fn inspect(arguments: &Inspect) -> Result<Answer, SessionError> {
    let session = Session::load(&arguments.start.request()?)?;
    let is_list = arguments.all || !arguments.words.is_empty();
    let mut values = Vec::new();
    if is_list {
        for info in session.search(&arguments.words.join(" ")) {
            values.push(Reading { info: info.clone(), data: session.read(&info.path, 0)? });
        }
    }
    let answer = Inspected {
        loaded: Loaded::from(&session),
        hover_control: session.hover_control()?,
        values: &values,
    };
    let text = if is_list {
        text::values(&values, &arguments.words)
    } else {
        text::model(&answer.loaded.model, answer.hover_control, &session)
    };
    // The list is for looking something up. `check` shows the warnings.
    let warnings = if is_list { &[] } else { session.warnings() };
    Answer::new(text, &answer, warnings)
}

fn bench(arguments: &Bench) -> Result<Answer, SessionError> {
    let report = rustaerial_session::bench(&BenchRequest {
        load: arguments.start.request()?,
        copies: arguments.copies.clone(),
        threads: arguments.threads.clone(),
        rounds: Some(arguments.rounds),
    })?;
    let mut answer = Answer::new(text::bench(&report), &report, &[])?;
    if !report.build.is_optimized {
        answer.warnings.push(
            "warning: this program was built without full optimisation, so these times say \
             nothing; build it with `cargo build --release`"
                .into(),
        );
    }
    if !report.failures.is_empty() {
        answer.end = End::Simulation;
    }
    Ok(answer)
}
