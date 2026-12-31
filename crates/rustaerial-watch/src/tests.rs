//! Trainings that are watched, by watchers of all kinds.
#![allow(
    clippy::cast_possible_truncation,
    clippy::cast_precision_loss,
    reason = "the numbers here are small"
)]

use std::io::{BufRead, BufReader, ErrorKind, Read, Write};
use std::path::{Path, PathBuf};
use std::sync::mpsc::channel;
use std::thread::sleep;
use std::time::{Duration, Instant};

use rustaerial_env::{BatchOptions, EnvBatch, Registry, ResetMode, Task};
use rustaerial_format::load_file;
use rustaerial_model::Quantity;
use tempfile::TempDir;

use crate::format::{LONGEST_MESSAGE, MOST_POINTS};
use crate::socket::{UnixListener, UnixStream};
use crate::*;

const LONG: Duration = Duration::from_secs(20);
const EXAMPLES: &str = concat!(env!("CARGO_MANIFEST_DIR"), "/../../examples");

fn model() -> PathBuf {
    Path::new(EXAMPLES).join("quadrotor.xml")
}

/// The hover example with short episodes, so that they end often and for both reasons.
fn batch(envs: usize, reset: ResetMode, time_limit: f64) -> EnvBatch<f32> {
    let text = std::fs::read_to_string(Path::new(EXAMPLES).join("hover.toml")).unwrap();
    let mut task = Task::from_toml(&text).unwrap();
    task.time_limit = time_limit;
    task.ends.truncate(1);
    task.ends[0].settings.insert("distance".into(), 0.6.into());
    let builder = load_file(model()).unwrap().builder;
    let options = BatchOptions { envs, reset, threads: Some(2), ..BatchOptions::default() };
    EnvBatch::new(&task, &builder, &options, Registry::default()).unwrap()
}

/// A policy that differs from step to step.
fn act(batch: &mut EnvBatch<f32>, step: u32) {
    for (index, action) in (0_u16..).zip(batch.actions_mut()) {
        *action = (f32::from(index) + step as f32).sin() * 0.6 - 0.2;
    }
}

struct Stage {
    folder: TempDir,
    batch: EnvBatch<f32>,
    broadcast: Broadcast,
    step: u32,
}

impl Stage {
    fn new() -> Self {
        let folder = tempfile::tempdir().unwrap();
        let options =
            Options { title: "a trial".into(), folder: Some(Folder::at(folder.path().join("t"))) };
        let mut broadcast = Broadcast::open(options).unwrap();
        let batch = batch(64, ResetMode::SameStep, 0.3);
        broadcast.show(&batch, Some(&model()));
        Self { folder, batch, broadcast, step: 0 }
    }

    fn step(&mut self) {
        act(&mut self.batch, self.step);
        self.batch.step().unwrap();
        self.broadcast.note(&self.batch);
        self.step += 1;
    }

    /// Trains until this is so.
    #[track_caller]
    fn until(&mut self, is_so: impl Fn() -> bool) {
        let begin = Instant::now();
        while !is_so() {
            assert!(begin.elapsed() < LONG, "it takes too long");
            self.step();
            sleep(Duration::from_micros(200));
        }
    }

    fn attach(&self) -> Watcher {
        let [path] = &Folder::at(self.folder.path().join("t")).trainings().unwrap()[..] else {
            panic!()
        };
        assert_eq!(path, self.broadcast.path());
        Watcher::attach(path, || {}).unwrap()
    }

    /// A connection without the manners of a [`Watcher`].
    fn connect(&self) -> UnixStream {
        let stream = UnixStream::connect(self.broadcast.path()).unwrap();
        stream.set_read_timeout(Some(LONG)).unwrap();
        stream
    }
}

#[track_caller]
fn wait(is_so: impl Fn() -> bool) {
    let begin = Instant::now();
    while !is_so() {
        assert!(begin.elapsed() < LONG, "it takes too long");
        sleep(Duration::from_millis(1));
    }
}

/// The requirement: results are the same to the last bit, whoever watches.
#[test]
fn a_training_is_the_same_with_and_without_watchers() {
    let mut stage = Stage::new();
    let mut alone = batch(64, ResetMode::SameStep, 0.3);
    let watchers = [stage.attach(), stage.attach(), stage.attach()];
    let deaf = stage.connect();
    (&deaf).write_all(b"{\"watch\": 1}\n").unwrap();
    for (env, watcher) in watchers.iter().enumerate() {
        watcher.watch(Some(env));
    }
    let begin = Instant::now();
    // At least so long that all are served.
    while stage.step < 2000 || begin.elapsed() < Duration::from_secs(1) {
        stage.step();
        act(&mut alone, stage.step - 1);
        alone.step().unwrap();
        for (watched, alone) in [
            (stage.batch.observations(), alone.observations()),
            (stage.batch.rewards(), alone.rewards()),
            (stage.batch.final_returns(), alone.final_returns()),
        ] {
            assert!(watched.iter().zip(alone).all(|(a, b)| a.to_bits() == b.to_bits()));
        }
    }
    for quantity in Quantity::ALL {
        assert_eq!(stage.batch.states().array(quantity), alone.states().array(quantity));
    }
    for (env, watcher) in watchers.iter().enumerate() {
        assert_eq!(watcher.seen().state.unwrap().env, env);
    }
}

/// In every mode of the resets. Without automatic ones, who waits is over for several steps.
#[test]
fn every_episode_is_counted_once() {
    const STEPS: u32 = 500;
    for reset in [ResetMode::SameStep, ResetMode::NextStep, ResetMode::Manual] {
        let mut stage = Stage::new();
        stage.batch = batch(64, reset, 0.3);
        stage.broadcast.show(&stage.batch, None);
        let watcher = stage.attach();
        let (mut episodes, mut actions, mut returns) = (0, 0, 0.0);
        let mut reasons = [0; 4];
        let mut waits = [false; 64];
        while stage.step < STEPS {
            if stage.step == STEPS - 1 {
                // So that this one does not have to wait for a later step to be told.
                sleep(Duration::from_millis(50));
            }
            stage.step();
            let batch = &mut stage.batch;
            for (env, waits) in waits.iter_mut().enumerate() {
                if (batch.ended()[env] || batch.timed_out()[env]) && !*waits {
                    episodes += 1;
                    actions += batch.final_lengths()[env];
                    returns += f64::from(batch.final_returns()[env]);
                    reasons[batch.reasons()[env] as usize] += 1;
                    *waits = reset == ResetMode::Manual;
                }
            }
            if stage.step % 3 == 0 && reset == ResetMode::Manual {
                batch.reset_some(&waits, None).unwrap();
                waits.fill(false);
            }
        }
        assert!(reasons[1] > 0 && reasons[3] > 0, "{reasons:?}");
        let steps = |watcher: &Watcher| -> u64 {
            watcher.seen().points.iter().map(|point| point.steps).sum()
        };
        wait(|| steps(&watcher) == 64 * u64::from(STEPS));
        let points = watcher.seen().points;
        assert_eq!(points.iter().map(|point| point.episodes).sum::<u64>(), episodes);
        for (reason, count) in reasons.iter().enumerate() {
            let counts = points.iter().filter_map(|point| point.reasons.get(reason));
            assert_eq!(counts.sum::<u64>(), *count, "{reason}");
        }
        let sum = |mean: fn(&Point) -> Option<f64>| -> f64 {
            points.iter().filter_map(|point| Some(mean(point)? * point.episodes as f64)).sum()
        };
        let near = |a: f64, b: f64| (a - b).abs() <= 1e-9 * b.abs();
        assert!(near(sum(|point| point.mean_length), actions.into()));
        assert!(near(sum(|point| point.mean_return), returns));
    }
}

#[test]
fn a_watcher_sees_what_there_is() {
    let mut stage = Stage::new();
    let (tell, told) = channel();
    let watcher = Watcher::attach(stage.broadcast.path(), move || {
        let _ = tell.send(());
    })
    .unwrap();
    told.recv_timeout(LONG).unwrap();
    let training = watcher.seen().training.unwrap();
    assert_eq!((&training.title[..], &training.task[..]), ("a trial", "hover"));
    assert_eq!((training.envs, training.batch, training.threads), (64, 1, 2));
    assert_eq!(training.agents, ["chassis"]);
    assert_eq!(training.reasons, ["running", "time_limit", "not_finite", "too_far"]);
    assert_eq!(training.process, std::process::id());
    assert!(training.model.as_ref().unwrap().is_absolute() && training.model_changed.is_some());

    assert_eq!(watcher.seen().state, None);
    watcher.watch(Some(63));
    // The state is one that the environment had. It need not be the last one, because it takes
    // some time to arrive.
    let (mut had, begin) = (Vec::new(), Instant::now());
    let state = loop {
        assert!(begin.elapsed() < LONG, "it takes too long");
        stage.step();
        let copy = stage.batch.states().copy(63).unwrap();
        let positions: Vec<f32> = copy.positions().iter().collect();
        had.push((stage.batch.actions_made()[63], positions, stage.batch.returns()[63]));
        if let Some(state) = watcher.seen().state.filter(|state| state.last.is_some()) {
            break state;
        }
        sleep(Duration::from_micros(200));
    };
    assert_eq!(state.env, 63);
    assert_eq!(state.steps, u64::from(state.actions * stage.batch.setup().steps_per_action));
    let positions = state.numbers["positions"].iter().map(|number| *number as f32).collect();
    let state = (state.actions, positions, state.returns[0] as f32);
    assert!(had.contains(&state), "{state:?}");
    // Another one, none, and one that is not there.
    watcher.watch(Some(5));
    stage.until(|| watcher.seen().state.is_some_and(|state| state.env == 5));
    watcher.watch(Some(64));
    stage.until(|| watcher.seen().problem.is_some());
    assert_eq!(
        watcher.seen().problem.unwrap(),
        "there is no environment 64: there are 64, counted from 0"
    );
    stage.until(|| !watcher.seen().points.is_empty());
    let progress = watcher.seen().progress;
    assert!(progress.steps > 0 && progress.time > 0.0 && progress.idle < 5.0);
    assert_eq!(watcher.seen().end, None);
}

#[test]
fn a_training_goes_on_with_other_environments() {
    let mut stage = Stage::new();
    let watcher = stage.attach();
    watcher.watch(Some(40));
    stage.until(|| watcher.seen().state.is_some());
    let before = watcher.seen().progress.steps;
    stage.batch = batch(8, ResetMode::SameStep, 0.5);
    stage.broadcast.show(&stage.batch, None);
    stage.until(|| watcher.seen().training.unwrap().batch == 2 && watcher.seen().problem.is_some());
    let seen = watcher.seen();
    assert_eq!((seen.training.unwrap().envs, seen.state), (8, None));
    assert!(seen.problem.unwrap().contains("no environment 40"));
    stage.until(|| watcher.seen().progress.steps > before);
}

#[test]
fn the_end_is_told_and_the_socket_is_gone() {
    let mut stage = Stage::new();
    let watchers = [stage.attach(), stage.attach()];
    stage.until(|| watchers.iter().all(|watcher| watcher.seen().training.is_some()));
    for _ in 0..10 {
        stage.step();
    }
    let steps = 64 * u64::from(stage.step);
    let path = stage.broadcast.path().to_owned();
    drop(stage.broadcast);
    for watcher in &watchers {
        wait(|| watcher.seen().end.is_some());
        assert_eq!(watcher.seen().end, Some(End::Over));
        assert_eq!(watcher.seen().progress.steps, steps);
    }
    assert!(!path.exists());
    let late = Watcher::attach(&path, || {}).unwrap();
    wait(|| late.seen().end.is_some());
    assert_eq!(late.seen().end, Some(End::Nobody));
}

/// It must cost neither time nor memory, and end soon.
#[test]
fn a_watcher_that_does_not_read_holds_up_nobody() {
    let mut stage = Stage::new();
    let deaf: Vec<UnixStream> = (0..5).map(|_| stage.connect()).collect();
    for stream in &deaf {
        (&*stream).write_all(b"{\"watch\":0}\n").unwrap();
    }
    let watcher = stage.attach();
    watcher.watch(Some(0));
    // Fills what the system keeps for them.
    let begin = Instant::now();
    let mut longest = Duration::ZERO;
    while begin.elapsed() < Duration::from_secs(3) {
        act(&mut stage.batch, stage.step);
        stage.batch.step().unwrap();
        let noting = Instant::now();
        stage.broadcast.note(&stage.batch);
        longest = longest.max(noting.elapsed());
        stage.step += 1;
    }
    // Any waiting for a watcher would be without end. The system may take the processor away.
    assert!(longest < Duration::from_secs(1), "{longest:?}");
    let seen = watcher.seen();
    assert!(seen.state.is_some() && seen.end.is_none());
    let begin = Instant::now();
    drop(stage.broadcast);
    assert!(begin.elapsed() < Duration::from_secs(2), "{:?}", begin.elapsed());
    wait(|| watcher.seen().end.is_some());
    // Those that did not read still find whole lines, but for the last.
    let mut text = String::new();
    BufReader::new(&deaf[0]).read_to_string(&mut text).unwrap();
    let whole = text.rfind('\n').unwrap();
    for line in text[..whole].lines() {
        serde_json::from_str::<Message>(line).unwrap();
    }
}

#[test]
fn rubbish_is_refused_and_disturbs_nobody() {
    let mut stage = Stage::new();
    let watcher = stage.attach();
    let long = vec![b'x'; 100_000];
    let deep = "[".repeat(900) + "\n";
    let rubbish: [(&[u8], &str); 7] = [
        (b"hello\n", "no request"),
        (b"\n", "no request"),
        (b"\xff\x00\x1b\n", "no request"),
        (b"{\"watch\":-1}\n", "no request"),
        (b"{\"watch\":1,\"stop\":true}\n", "no request"),
        (deep.as_bytes(), "no request"),
        (&long, "too long"),
    ];
    for (sent, answer) in rubbish {
        let stream = stage.connect();
        // It may hang up before it has all.
        let _ = (&stream).write_all(sent);
        let mut problems = Vec::new();
        for line in BufReader::new(&stream).lines() {
            // A connection that is closed while there is something to read can end like this.
            let Ok(line) = line else { break };
            if let Message::Problem(problem) = serde_json::from_str(&line).unwrap() {
                problems.push(problem);
            }
        }
        // Systems may forget what was said when the rest was not read.
        if sent.len() < 1000 {
            assert!(problems.len() == 1 && problems[0].contains(answer), "{problems:?}");
        }
    }
    // Requests without end.
    let eager = stage.connect();
    eager.set_nonblocking(true).unwrap();
    let begin = Instant::now();
    while begin.elapsed() < Duration::from_millis(500) {
        match (&eager).write(b"{\"watch\":1}\n{\"watch\":2}\n") {
            Err(error) if error.kind() != ErrorKind::WouldBlock => break,
            _ => stage.step(),
        }
    }
    let steps = watcher.seen().progress.steps;
    stage.until(|| watcher.seen().progress.steps > steps);
    assert_eq!(watcher.seen().end, None);
}

#[test]
fn too_many_watchers_are_sent_away() {
    let mut stage = Stage::new();
    let watchers: Vec<Watcher> = (0..17).map(|_| stage.attach()).collect();
    let refused = |watcher: &&Watcher| matches!(watcher.seen().end, Some(End::Impossible(_)));
    stage.until(|| watchers.iter().filter(refused).count() == 1);
    let end = watchers.iter().find(refused).unwrap().seen().end;
    assert_eq!(end, Some(End::Impossible("16 others watch already".into())));
    drop(watchers);
    // There is room again.
    let watcher = {
        sleep(Duration::from_millis(500));
        stage.attach()
    };
    stage.until(|| watcher.seen().training.is_some());
}

/// What a watcher makes of a socket on which something else listens.
fn hear(said: &[u8]) -> End {
    let folder = tempfile::tempdir().unwrap();
    let path = folder.path().join("1-0.sock");
    let listener = UnixListener::bind(&path).unwrap();
    let watcher = Watcher::attach(&path, || {}).unwrap();
    let (mut stream, _) = listener.accept().unwrap();
    let _ = stream.write_all(said);
    drop(stream);
    wait(|| watcher.seen().end.is_some());
    watcher.seen().end.unwrap()
}

#[test]
fn a_watcher_believes_nothing() {
    let first = |version: u32| {
        let training = Training { version, ..Training::default() };
        serde_json::to_string(&Message::Training(training)).unwrap() + "\n"
    };
    let after = |line: &str| hear((first(VERSION) + line).as_bytes());
    let impossible = |end: End| match end {
        End::Impossible(text) => text,
        other => panic!("{other:?}"),
    };
    assert_eq!(hear(b""), End::Lost);
    assert_eq!(after(""), End::Lost);
    assert_eq!(after("{\"progress\":{\"ti"), End::Lost);
    assert_eq!(after("{\"end\":{}}\n"), End::Over);
    assert!(impossible(hear(b"HTTP/1.1 200 OK\r\n")).contains("no training"));
    assert!(impossible(hear(first(2).as_bytes())).contains("newer version"));
    assert!(impossible(hear(first(0).as_bytes())).contains("older version"));
    // A later version may say everything else differently.
    assert!(impossible(hear(b"{\"training\":{\"version\":9}}\n")).contains("newer version"));
    assert!(impossible(after("{\"other\":1}\n")).contains("unknown"));
    assert!(impossible(after("{\"points\":{\"first\":3,\"list\":[]}}\n")).contains("do not fit"));
    let many = vec![Point::default(); MOST_POINTS + 1];
    let many = serde_json::to_string(&Message::Points(Points { first: 0, list: many })).unwrap();
    assert!(impossible(after(&(many + "\n"))).contains("do not fit"));
    assert!(impossible(after(&"x".repeat(LONGEST_MESSAGE + 1))).contains("too long"));
}
