//! The side of a program that watches.

use std::io::{BufRead, BufReader, Read, Write};
use std::path::{Path, PathBuf};
use std::sync::mpsc::{Receiver, Sender, channel};
use std::sync::{Arc, Mutex, PoisonError};
use std::thread::Builder;
use std::{io, net};

use serde::Deserialize;

use crate::folder::connect;
use crate::format::{
    LONGEST_MESSAGE, LONGEST_REQUEST, MOST_POINTS, Message, Point, Points, Progress, Request,
    State, Training, VERSION, line,
};
use crate::socket::UnixStream;

/// What is known about a training.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Seen {
    /// What runs, after its first message.
    pub training: Option<Arc<Training>>,
    /// How it went.
    pub points: Arc<Vec<Point>>,
    /// How far it is.
    pub progress: Progress,
    /// The newest state of the environment that was asked for.
    pub state: Option<Arc<State>>,
    /// What it said about a request.
    pub problem: Option<String>,
    /// Why nothing more will come.
    pub end: Option<End>,
}

/// Why nothing more comes from a training.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum End {
    /// It ended in order.
    Over,
    /// The connection ended without a word: it crashed, or somebody stopped it.
    Lost,
    /// Nobody listens at this socket any more.
    Nobody,
    /// It cannot be watched, for this reason.
    Impossible(String),
}

/// Watches a training. Dropping it ends that, which the training does not notice.
#[derive(Debug)]
pub struct Watcher {
    path: PathBuf,
    seen: Arc<Mutex<Seen>>,
    requests: Sender<Request>,
}

impl Watcher {
    /// Attaches to the training that listens at this socket. It returns at once. `tell` is
    /// called whenever there is something new to [see](Self::seen), from another thread.
    ///
    /// # Errors
    ///
    /// When the system gives no thread.
    pub fn attach(path: &Path, tell: impl Fn() + Send + 'static) -> io::Result<Self> {
        let seen = Arc::<Mutex<Seen>>::default();
        let (requests, asked) = channel();
        let (board, socket) = (Board { seen: Arc::clone(&seen), tell }, path.to_owned());
        // Whatever the other side does, only this thread waits for it.
        Builder::new().name("watcher".into()).spawn(move || {
            use io::ErrorKind::{ConnectionRefused, NotFound};
            let end = match connect(&socket) {
                Ok(stream) => read(stream, asked, &board),
                Err(error) if matches!(error.kind(), ConnectionRefused | NotFound) => End::Nobody,
                Err(error) => End::Impossible(error.to_string()),
            };
            board.change(|seen| seen.end = Some(end));
        })?;
        Ok(Self { path: path.to_owned(), seen, requests })
    }

    /// The socket.
    #[must_use]
    pub fn path(&self) -> &Path {
        &self.path
    }

    /// Asks for the state of an environment from now on, or for none.
    pub fn watch(&self, env: Option<usize>) {
        // Without a listener, the end is known already.
        let _ = self.requests.send(Request::Watch(env));
    }

    /// Everything that is known now. It costs little.
    #[must_use]
    pub fn seen(&self) -> Seen {
        self.seen.lock().unwrap_or_else(PoisonError::into_inner).clone()
    }
}

/// Where the thread writes what it hears.
struct Board<F> {
    seen: Arc<Mutex<Seen>>,
    tell: F,
}

impl<F: Fn()> Board<F> {
    fn change<R>(&self, change: impl FnOnce(&mut Seen) -> R) -> R {
        let result = change(&mut self.seen.lock().unwrap_or_else(PoisonError::into_inner));
        (self.tell)();
        result
    }
}

/// Sends requests until the watcher is dropped, and then ends the connection, which also ends
/// the thread that reads.
fn ask(mut stream: &UnixStream, asked: &Receiver<Request>) {
    for request in asked {
        let line = line(&request, LONGEST_REQUEST).unwrap_or_default();
        if stream.write_all(&line).is_err() {
            break;
        }
    }
    let _ = stream.shutdown(net::Shutdown::Both);
}

/// Reads until there is no more, and says why.
fn read(stream: UnixStream, asked: Receiver<Request>, board: &Board<impl Fn()>) -> End {
    let sender = stream.try_clone().and_then(|stream| {
        Builder::new().name("requests".into()).spawn(move || ask(&stream, &asked))
    });
    if let Err(error) = sender {
        return End::Impossible(error.to_string());
    }
    let mut stream = BufReader::new(stream);
    let mut text = Vec::new();
    let mut is_known = false;
    loop {
        text.clear();
        let most = LONGEST_MESSAGE as u64;
        match stream.by_ref().take(most).read_until(b'\n', &mut text) {
            Ok(_) if text.last() == Some(&b'\n') => {}
            Ok(_) if text.len() == LONGEST_MESSAGE => {
                return End::Impossible("it sent a line that is too long".into());
            }
            Ok(_) | Err(_) => return End::Lost,
        }
        if !is_known && let Err(end) = check_version(&text) {
            return end;
        }
        is_known = true;
        let message = match serde_json::from_slice(&text) {
            Ok(Message::End {}) => return End::Over,
            Ok(message) => message,
            Err(error) => return End::Impossible(format!("it sent something unknown: {error}")),
        };
        if !board.change(|seen| seen.take(message)) {
            return End::Impossible("it sent points that do not fit".into());
        }
    }
}

/// Another version can say everything else in another way.
fn check_version(line: &[u8]) -> Result<(), End> {
    #[derive(Deserialize)]
    #[serde(rename_all = "snake_case")]
    enum First {
        Training { version: u32 },
        Problem(String),
    }
    match serde_json::from_slice(line) {
        Ok(First::Training { version: VERSION }) => Ok(()),
        Ok(First::Training { version }) => {
            let which = if version > VERSION { "newer" } else { "older" };
            Err(End::Impossible(format!("it runs with a {which} version of rustaerial")))
        }
        Ok(First::Problem(problem)) => Err(End::Impossible(problem)),
        Err(_) => Err(End::Impossible("this is no training".into())),
    }
}

impl Seen {
    /// Returns whether the message makes sense.
    fn take(&mut self, message: Message) -> bool {
        match message {
            Message::Training(training) => {
                self.training = Some(Arc::new(training));
                self.state = None;
            }
            Message::Points(Points { first, list }) => {
                if first > self.points.len() || first.saturating_add(list.len()) > MOST_POINTS {
                    return false;
                }
                let points = Arc::make_mut(&mut self.points);
                points.truncate(first);
                points.extend(list);
            }
            Message::Progress(progress) => self.progress = progress,
            Message::State(state) => {
                self.state = Some(Arc::new(state));
                self.problem = None;
            }
            Message::Problem(problem) => self.problem = Some(problem),
            Message::End {} => {}
        }
        true
    }
}
