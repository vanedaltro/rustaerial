//! The thread of a training that talks to watchers. It waits for none of them.

use std::io::{ErrorKind, Read, Write};
use std::thread;
use std::time::{Duration, Instant};

use crate::broadcast::{Shared, lock};
use crate::format::{LONGEST_MESSAGE, LONGEST_REQUEST, Message, Progress, Request, State, line};
use crate::history::{Counts, History};
use crate::socket::{UnixListener, UnixStream};

/// More are sent away.
const MOST_WATCHERS: usize = 16;
/// The time between two looks at everything, with and without watchers.
const TICK: Duration = Duration::from_nanos(1_000_000_000 / 30);
const IDLE: Duration = Duration::from_millis(200);
/// The same while a watcher takes a long message piece by piece.
const PIECE: Duration = Duration::from_millis(1);
/// The time between two messages about the progress.
const PROGRESS: Duration = Duration::from_millis(500);
/// Who takes nothing for this long is left alone.
const PATIENCE: Duration = Duration::from_secs(10);
/// How long the last words may take.
const GOODBYE: Duration = Duration::from_millis(200);

/// What there is to tell.
struct News {
    training: Vec<u8>,
    /// Changes with `training`.
    edition: u32,
    /// How many environments it has.
    envs: usize,
    history: History,
    progress: Progress,
    states: Vec<State>,
    /// Changes with `states`.
    number: u64,
}

/// Runs until the training is over.
pub fn serve(listener: &UnixListener, shared: &Shared) {
    let begin = Instant::now();
    let mut watchers: Vec<Watcher> = Vec::new();
    let mut news = News {
        training: Vec::new(),
        edition: u32::MAX,
        envs: 0,
        history: History::new(),
        progress: Progress::default(),
        states: Vec::new(),
        number: 0,
    };
    loop {
        // One each time is enough, and nobody can keep it busy with this.
        if let Ok((stream, _)) = listener.accept()
            && stream.set_nonblocking(true).is_ok()
        {
            watchers.push(Watcher::new(stream, watchers.len() >= MOST_WATCHERS));
        }
        let is_over = news.update(shared, begin, &watchers);
        watchers.retain_mut(|watcher| watcher.serve(&news));
        if is_over {
            // The last word about the progress has to be true.
            for watcher in &mut watchers {
                watcher.progress = None;
            }
            break;
        }
        let has_pieces = watchers.iter().any(|watcher| watcher.is_taking);
        thread::park_timeout(match watchers.len() {
            0 => IDLE,
            _ if has_pieces => PIECE,
            _ => TICK,
        });
    }
    let end = Instant::now();
    while !watchers.is_empty() && end.elapsed() < GOODBYE {
        watchers.retain_mut(|watcher| watcher.say_goodbye(&news));
        thread::sleep(PIECE);
    }
}

impl News {
    /// Takes what the training left. Returns whether it is over.
    fn update(&mut self, shared: &Shared, begin: Instant, watchers: &[Watcher]) -> bool {
        let mut wanted: Vec<usize> = watchers.iter().filter_map(|watcher| watcher.env).collect();
        wanted.sort_unstable();
        wanted.dedup();
        let training;
        let (counts, seen, is_over) = {
            let mut table = lock(shared);
            training = (table.edition != self.edition).then(|| table.training.clone());
            self.edition = table.edition;
            if table.wanted != wanted {
                table.wanted = wanted;
            }
            if training.is_some() {
                self.states.clear();
            }
            if !table.states.is_empty() {
                self.states = std::mem::take(&mut table.states);
                self.number += 1;
            }
            (std::mem::take(&mut table.counts), table.seen, table.is_over)
        };
        if let Some(training) = training {
            self.envs = training.envs;
            let long = || Message::Problem("the description of this training is too long".into());
            self.training = line(&Message::Training(training), LONGEST_MESSAGE)
                .or_else(|| line(&long(), LONGEST_MESSAGE))
                .unwrap_or_default();
        }
        self.count(&counts, begin.elapsed().as_secs_f64(), seen.elapsed().as_secs_f64());
        is_over
    }

    fn count(&mut self, counts: &Counts, time: f64, idle: f64) {
        self.history.add(counts, time);
        let Progress { steps, episodes, .. } = self.progress;
        let (steps, episodes) = (steps + counts.steps, episodes + counts.episodes);
        self.progress = Progress { time, steps, episodes, idle };
    }
}

/// Somebody who watches.
struct Watcher {
    stream: UnixStream,
    /// What of a line is still to be sent. The next one is only made when this is gone, so a
    /// slow watcher needs no more memory than a fast one, and misses what is old by then.
    rest: Vec<u8>,
    sent: usize,
    /// Whether it took a part of a message just now.
    is_taking: bool,
    /// When it took something last.
    took: Instant,
    /// The beginning of what it asks for.
    asked: Vec<u8>,
    /// The environment that it wants to see.
    env: Option<usize>,
    /// The editions of the training and the history that it knows, and how many points.
    training: Option<u32>,
    history: u32,
    points: usize,
    /// When it heard of the progress.
    progress: Option<Instant>,
    /// The number of the last state that it got.
    state: u64,
    problem: Option<String>,
    /// Whether nothing comes after what is said now.
    is_last: bool,
}

/// What became of a watcher.
#[derive(Clone, Copy, PartialEq, Eq)]
enum Sent {
    /// It has everything.
    All,
    /// It takes no more for now.
    Part,
    Gone,
}

impl Watcher {
    fn new(stream: UnixStream, is_too_many: bool) -> Self {
        let problem = is_too_many.then(|| format!("{MOST_WATCHERS} others watch already"));
        Self {
            stream,
            rest: Vec::new(),
            sent: 0,
            is_taking: false,
            took: Instant::now(),
            asked: Vec::new(),
            env: None,
            training: None,
            history: 0,
            points: 0,
            progress: None,
            state: 0,
            problem,
            is_last: is_too_many,
        }
    }

    /// Hears what it wants, and tells what is new. Returns whether it is still there.
    fn serve(&mut self, news: &News) -> bool {
        self.is_taking = false;
        if !self.is_last && !self.listen() {
            return false;
        }
        if let Some(env) = self.env.filter(|env| *env >= news.envs) {
            let envs = news.envs;
            self.env = None;
            self.problem =
                Some(format!("there is no environment {env}: there are {envs}, counted from 0"));
        }
        loop {
            match self.send() {
                Sent::Gone => return false,
                Sent::Part => return self.took.elapsed() < PATIENCE,
                Sent::All => {}
            }
            // Something else would end this one day.
            match self.next(news) {
                Some(line) => (self.rest, self.sent) = (line, 0),
                None => return !self.is_last,
            }
        }
    }

    /// Sends what is left, and that it is over. Returns whether there is more to do.
    fn say_goodbye(&mut self, news: &News) -> bool {
        match self.send() {
            Sent::Gone => false,
            Sent::Part => true,
            Sent::All if self.is_last => false,
            Sent::All => {
                let next = self.next(news).or_else(|| {
                    self.is_last = true;
                    line(&Message::End {}, LONGEST_MESSAGE)
                });
                (self.rest, self.sent) = (next.unwrap_or_default(), 0);
                true
            }
        }
    }

    fn send(&mut self) -> Sent {
        while self.sent < self.rest.len() {
            match self.stream.write(&self.rest[self.sent..]) {
                Ok(0) => return Sent::Gone,
                Ok(count) => {
                    self.sent += count;
                    self.took = Instant::now();
                    self.is_taking = true;
                }
                Err(error) if error.kind() == ErrorKind::Interrupted => {}
                Err(error) if error.kind() == ErrorKind::WouldBlock => return Sent::Part,
                Err(_) => return Sent::Gone,
            }
        }
        self.is_taking = false;
        // Who has everything may take a while until there is more.
        self.took = Instant::now();
        Sent::All
    }

    /// The most important thing that it does not know.
    fn next(&mut self, news: &News) -> Option<Vec<u8>> {
        if let Some(problem) = self.problem.take() {
            return line(&Message::Problem(problem), LONGEST_MESSAGE);
        }
        if self.is_last {
            return None;
        }
        if self.training != Some(news.edition) {
            self.training = Some(news.edition);
            return Some(news.training.clone());
        }
        if self.history != news.history.edition {
            (self.history, self.points) = (news.history.edition, 0);
        }
        if self.points < news.history.len() {
            let points = news.history.points(self.points);
            self.points = news.history.len();
            return line(&Message::Points(points), LONGEST_MESSAGE);
        }
        if self.progress.is_none_or(|told| told.elapsed() >= PROGRESS) {
            self.progress = Some(Instant::now());
            return line(&Message::Progress(news.progress.clone()), LONGEST_MESSAGE);
        }
        if self.state != news.number {
            self.state = news.number;
            let state = news.states.iter().find(|state| Some(state.env) == self.env)?;
            let line = line(&Message::State(state.clone()), LONGEST_MESSAGE);
            if line.is_none() {
                self.env = None;
                self.problem = Some("this environment is too large to be sent".into());
                return self.next(news);
            }
            return line;
        }
        None
    }

    /// Reads requests. Returns whether it is still there.
    fn listen(&mut self) -> bool {
        // One time is enough in a tick, so that nobody keeps the thread busy.
        let mut piece = [0; LONGEST_REQUEST];
        match self.stream.read(&mut piece) {
            Ok(0) => return false,
            Ok(count) => self.asked.extend_from_slice(&piece[..count]),
            Err(error)
                if matches!(error.kind(), ErrorKind::WouldBlock | ErrorKind::Interrupted) =>
            {
                return true;
            }
            Err(_) => return false,
        }
        while let Some(end) = self.asked.iter().position(|byte| *byte == b'\n') {
            let request = serde_json::from_slice(&self.asked[..end]);
            self.asked.drain(..=end);
            match request {
                Ok(Request::Watch(env)) => self.env = env,
                Err(error) => self.refuse(&format!("this is no request: {error}")),
            }
        }
        if self.asked.len() > LONGEST_REQUEST {
            self.refuse("this line is too long");
        }
        true
    }

    fn refuse(&mut self, problem: &str) {
        self.problem = Some(problem.to_owned());
        self.is_last = true;
        self.asked.clear();
    }
}
