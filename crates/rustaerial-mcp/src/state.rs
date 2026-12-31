//! What the server keeps between calls. The protocol has no sessions: a client gets a name
//! such as `model-1` for what it made, and gives it with later calls.

use std::collections::BTreeMap;
use std::sync::{Arc, Mutex, MutexGuard, PoisonError, TryLockError};

use rustaerial_session::{Session, Table};
use serde_json::Value;

use crate::answer::Refusal;
use crate::folders::Folders;
use crate::limits::Limits;
use crate::work::{Places, Stop};

/// Everything that calls share.
pub struct State {
    /// The folders for files.
    pub folders: Arc<Folders>,
    /// The limits.
    pub limits: Limits,
    /// The models that were loaded.
    pub models: Shelf<Model>,
    /// What runs gave.
    pub results: Shelf<RunResult>,
    pub(crate) places: Places,
    /// Stops all calls.
    pub(crate) stop: Stop,
}

impl State {
    /// The state of a new server.
    #[must_use]
    pub fn new(folders: Folders, limits: Limits) -> Self {
        Self {
            folders: Arc::new(folders),
            models: Shelf::new(
                "model",
                limits.models,
                limits.kept_bytes,
                "load it again with load_model",
            ),
            results: Shelf::new(
                "result",
                limits.results,
                // Each has its own limit already.
                u64::MAX,
                "make it again with run and from_start, and save what you need for longer with \
                 save_result",
            ),
            places: Places::new(limits.calls_at_once, limits.calls_waiting),
            stop: Stop::default(),
            limits,
        }
    }
}

/// A model that was loaded.
pub struct Model {
    session: Mutex<Session>,
    /// The memory that it needs without the changes at its start.
    bytes: u64,
}

impl Model {
    /// A model at its start, for which so many bytes of memory were asked.
    #[must_use]
    pub fn new(session: Session, bytes: u64) -> Self {
        let bytes = bytes.saturating_sub(session.change_bytes());
        Self { session: Mutex::new(session), bytes }
    }

    /// The memory that it needs now. `session` is its own.
    pub(crate) fn bytes_with_changes(&self, session: &Session) -> u64 {
        self.bytes.saturating_add(session.change_bytes())
    }

    /// The session, for one call alone.
    ///
    /// # Errors
    ///
    /// When another call uses it, or has left it damaged.
    pub fn session(&self) -> Result<MutexGuard<'_, Session>, Refusal> {
        self.session.try_lock().map_err(|error| match error {
            TryLockError::WouldBlock => Refusal::new(
                "Another call uses this model now. Wait for its answer, then call again.",
            ),
            TryLockError::Poisoned(_) => Refusal::new(
                "An earlier call with this model has failed inside the server. Load it again.",
            ),
        })
    }
}

/// What a run gave.
#[derive(Debug)]
pub struct RunResult {
    /// The curves.
    pub table: Table,
    /// What its answer said about the run as a whole.
    pub run: Value,
}

/// Keeps things of one kind by their names, up to a number. The one that was not used for
/// longest makes room for a new one, so that nobody has to clean up.
#[derive(Debug)]
pub struct Shelf<T> {
    kind: &'static str,
    most: usize,
    /// The most memory of all together.
    bytes: u64,
    /// How to get one again that is gone.
    again: &'static str,
    things: Mutex<Things<T>>,
}

#[derive(Debug)]
struct Things<T> {
    /// By number.
    kept: BTreeMap<u64, Kept<T>>,
    last: u64,
    uses: u64,
}

#[derive(Debug)]
struct Kept<T> {
    /// The moment of the last use.
    used: u64,
    bytes: u64,
    thing: Arc<T>,
}

impl<T> Things<T> {
    /// Gives up those that were not used for longest, until there are no more than `most` and a
    /// new one with so many bytes stays below `all_bytes` with them, or until there are none.
    /// Returns the numbers of those that are gone.
    fn make_room(&mut self, bytes: u64, most: usize, all_bytes: u64) -> Vec<u64> {
        let mut gone = Vec::new();
        while let Some((&oldest, _)) = self.kept.iter().min_by_key(|(_, kept)| kept.used) {
            let all = self.kept.values().fold(bytes, |all, kept| all.saturating_add(kept.bytes));
            if self.kept.len() <= most && all <= all_bytes {
                break;
            }
            self.kept.remove(&oldest);
            gone.push(oldest);
        }
        gone
    }
}

impl<T> Shelf<T> {
    /// An empty one for so many things, and so many bytes of memory. `kind` is what names begin
    /// with, and `again` completes the sentence "it is gone; ...".
    #[must_use]
    pub fn new(kind: &'static str, most: usize, bytes: u64, again: &'static str) -> Self {
        let things = Mutex::new(Things { kept: BTreeMap::new(), last: 0, uses: 0 });
        Self { kind, most, bytes, again, things }
    }

    /// Nothing in here can be left half done by a panic.
    fn things(&self) -> MutexGuard<'_, Things<T>> {
        self.things.lock().unwrap_or_else(PoisonError::into_inner)
    }

    /// Keeps a thing that needs so many bytes. Returns its name, and the names of those that
    /// had to go for it.
    pub fn put(&self, thing: T, bytes: u64) -> (String, Vec<String>) {
        let mut things = self.things();
        let gone = things.make_room(bytes, self.most.saturating_sub(1), self.bytes);
        things.last += 1;
        things.uses += 1;
        let (number, used) = (things.last, things.uses);
        things.kept.insert(number, Kept { used, bytes, thing: Arc::new(thing) });
        (self.name_of(number), self.names_of(&gone))
    }

    /// Says that a thing needs more or less memory now. Others make room for it if it has to be:
    /// their names are returned.
    pub fn resize(&self, name: &str, bytes: u64) -> Vec<String> {
        let mut things = self.things();
        // Another call can have taken its place in the meantime.
        let Some(number) = self.number_of(name) else { return Vec::new() };
        let Some(own) = things.kept.remove(&number) else { return Vec::new() };
        let gone = things.make_room(bytes, self.most.saturating_sub(1), self.bytes);
        things.kept.insert(number, Kept { bytes, ..own });
        self.names_of(&gone)
    }

    fn name_of(&self, number: u64) -> String {
        format!("{}-{number}", self.kind)
    }

    fn names_of(&self, numbers: &[u64]) -> Vec<String> {
        numbers.iter().map(|number| self.name_of(*number)).collect()
    }

    fn number_of(&self, name: &str) -> Option<u64> {
        name.strip_prefix(self.kind)?.strip_prefix('-')?.parse().ok()
    }

    /// The thing with this name.
    ///
    /// # Errors
    ///
    /// When there is none, or no longer.
    pub fn get(&self, name: &str) -> Result<Arc<T>, Refusal> {
        let number = self.number_of(name);
        let mut things = self.things();
        things.uses += 1;
        let used = things.uses;
        if let Some(kept) = number.and_then(|number| things.kept.get_mut(&number)) {
            kept.used = used;
            return Ok(Arc::clone(&kept.thing));
        }
        let was_there = number.is_some_and(|number| (1..=things.last).contains(&number));
        let known = self.names_of(&things.kept.keys().copied().collect::<Vec<_>>());
        let summary = if was_there {
            format!(
                "This {} is gone, because only the last {} are kept, and fewer if they are very \
                 large; {}.",
                self.kind, self.most, self.again
            )
        } else {
            format!("There is no {} with this name; the server has those in `known`.", self.kind)
        };
        Err(Refusal::new(summary).with("asked_for", &name).with("known", &known))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_full_shelf_gives_up_what_was_not_used_for_longest() {
        let shelf = Shelf::new("result", 2, 100, "run again");
        assert_eq!([shelf.put('a', 1).0, shelf.put('b', 1).0], ["result-1", "result-2"]);
        assert_eq!(*shelf.get("result-1").unwrap(), 'a');
        assert_eq!(shelf.put('c', 1), ("result-3".into(), vec!["result-2".into()]));
        let gone = shelf.get("result-2").unwrap_err().to_string();
        assert!(gone.contains("only the last 2 are kept"), "{gone}");
        assert_eq!(*shelf.get("result-1").unwrap(), 'a');
        for wrong in ["result-4", "result-0", "result", "result--1", "model-1", "", "1"] {
            let error = shelf.get(wrong).unwrap_err().to_string();
            assert!(error.contains("There is no result"), "{wrong}: {error}");
        }
    }

    #[test]
    fn large_things_make_room_too_and_the_last_one_is_always_kept() {
        let shelf = Shelf::new("model", 8, 100, "load it again");
        for (thing, bytes) in [('a', 40), ('b', 40), ('c', 30)] {
            shelf.put(thing, bytes);
        }
        assert!(shelf.get("model-1").is_err() && shelf.get("model-2").is_ok());
        assert_eq!(shelf.put('d', u64::MAX).1, ["model-3", "model-2"].map(String::from));
        assert!(shelf.get("model-3").is_err());
        assert_eq!(*shelf.get("model-4").unwrap(), 'd');
    }

    #[test]
    fn a_thing_that_grows_makes_the_others_go() {
        let shelf = Shelf::new("model", 3, 100, "load it again");
        for thing in ['a', 'b', 'c'] {
            shelf.put(thing, 30);
        }
        assert_eq!(shelf.resize("model-1", 40), Vec::<String>::new());
        assert!((1..=3).all(|number| shelf.get(&format!("model-{number}")).is_ok()));
        // The others were used later, but it is the one that somebody works with.
        assert_eq!(shelf.resize("model-1", 60), ["model-2"]);
        assert!(shelf.get("model-2").is_err() && shelf.get("model-3").is_ok());
        shelf.resize("model-1", u64::MAX);
        assert!(shelf.get("model-1").is_ok() && shelf.get("model-3").is_err());
        shelf.resize("model-3", 1);
        shelf.resize("nothing", 1);
    }
}
