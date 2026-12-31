//! The screen for trainings that run in other processes: a list of them, and [`view`] for the
//! one that a person chose.
//!
//! Each training has a [`Watcher`] with its own thread, so one that does not answer holds up
//! nothing here. What this screen shows is only what they have heard.

mod keys;
mod remote;
mod view;

use std::path::PathBuf;
use std::sync::mpsc::{RecvTimeoutError, Sender, channel};
use std::thread::Builder;
use std::time::Duration;

use rustaerial_session::SessionError;
use rustaerial_watch::{End, Folder, Point, Seen, Watcher};
use termite::{Node, PointerButton, PointerKind, Size};

use crate::TuiError;
use crate::keys::{Key, Section, find, hints};
use crate::list::{List, Move};
use crate::paper::Paper;
use crate::prompt::TYPING;
use crate::scene::Scene;
use crate::screen::{Bell, Screen};
use crate::shell::COMMON;
use crate::text::{count, fit, fixed_or_dash, whole, wrap};
use crate::theme::{Ink, Theme};
use keys::{Action, LIST, VIEW};
use view::View;

/// How often to look for new trainings.
const LOOK: Duration = Duration::from_secs(2);
/// A training says twice in a second how far it is. After this long without a word, it hangs.
const SILENCE: Duration = Duration::from_secs(3);
/// More are not watched at the same time.
const MOST: usize = 64;

/// A training with what is known of it.
pub struct Entry {
    path: PathBuf,
    /// Not there in tests of what is shown.
    watcher: Option<Watcher>,
    /// The environment whose states were asked for.
    env: Option<usize>,
    pub seen: Seen,
    /// How long ago it said how far it is.
    silent: Duration,
    /// The connection ended without a word. So it does after a crash, but also when this
    /// program was stopped for so long that the training gave up waiting. Who attaches again
    /// finds out.
    is_cut: bool,
}

impl Entry {
    fn new(path: PathBuf) -> Self {
        Self {
            path,
            watcher: None,
            env: None,
            seen: Seen::default(),
            silent: Duration::ZERO,
            is_cut: false,
        }
    }

    /// Attaches to a training, for the first time or again.
    fn attach(&mut self, bell: Bell) -> std::io::Result<()> {
        let watcher = Watcher::attach(&self.path, move || bell.ring())?;
        if self.env.is_some() {
            watcher.watch(self.env);
        }
        self.watcher = Some(watcher);
        Ok(())
    }

    fn update(&mut self, elapsed: Duration) {
        let Some(watcher) = &self.watcher else { return };
        let mut heard = watcher.seen();
        if heard.training.is_none() {
            // What an earlier connection said stays until this one says more.
            if let Some(end) = heard.end {
                self.is_cut = false;
                let was_there = self.seen.training.is_some();
                let has_crashed = was_there && end == End::Nobody;
                self.seen.end = Some(if has_crashed { End::Lost } else { end });
            }
            self.silent += elapsed;
            return;
        }
        self.is_cut = heard.end == Some(End::Lost);
        if self.is_cut {
            heard.end = None;
        }
        let is_news = heard.progress != self.seen.progress;
        self.silent = if is_news { Duration::ZERO } else { self.silent + elapsed };
        self.seen = heard;
    }

    /// Whether nothing more comes from it, although there may be a training that goes on.
    fn needs_another(&self) -> bool {
        self.watcher.as_ref().is_some_and(|watcher| watcher.seen().end.is_some())
    }

    /// Asks for the states of an environment, or for none.
    pub fn watch(&mut self, env: Option<usize>) {
        self.env = env;
        if let Some(watcher) = &self.watcher {
            watcher.watch(env);
        }
    }

    /// How it goes, in a few words.
    pub fn status(&self) -> (String, Ink) {
        let idle = self.seen.progress.idle;
        match &self.seen.end {
            Some(End::Over) => return ("ended".into(), Ink::Accent),
            Some(End::Lost) => return ("crashed or was stopped".into(), Ink::Bad),
            Some(End::Nobody) => return ("is gone".into(), Ink::Bad),
            Some(End::Impossible(_)) => return ("cannot be watched".into(), Ink::Bad),
            None if self.is_cut => return ("connection lost".into(), Ink::Warning),
            None => {}
        }
        match &self.seen.training {
            _ if self.silent > SILENCE => ("does not answer".into(), Ink::Warning),
            None => ("connecting".into(), Ink::Faint),
            Some(training) if training.batch == 0 => ("has not begun".into(), Ink::Faint),
            // Between the steps, most trainings learn from what they saw.
            Some(_) if idle >= 1.0 => (format!("no steps for {idle:.0} s"), Ink::Accent),
            Some(_) => ("running".into(), Ink::Good),
        }
    }

    /// What it is called.
    pub fn title(&self) -> String {
        match &self.seen.training {
            Some(training) if !training.title.is_empty() => training.title.clone(),
            Some(training) if !training.task.is_empty() => training.task.clone(),
            _ => self.path.file_stem().unwrap_or_default().to_string_lossy().into_owned(),
        }
    }

    /// Whether this is the training that somebody named: by its title or a part of it, by the
    /// number of its process, or by its socket.
    fn is_called(&self, name: &str) -> bool {
        let Some(training) = &self.seen.training else { return false };
        training.process.to_string() == name
            || self.path.as_os_str() == name
            || training.title.to_lowercase().contains(&name.to_lowercase())
    }
}

/// The last parts of a training. One alone can be all learning and no steps.
fn recent(points: &[Point]) -> &[Point] {
    &points[points.len().saturating_sub(10)..]
}

/// Steps in a second, with the time in which it learns.
fn recent_speed(points: &[Point]) -> Option<f64> {
    let points = recent(points);
    let time: f64 = points.iter().map(|point| point.to - point.from).sum();
    #[allow(clippy::cast_precision_loss, reason = "nobody needs so many digits")]
    let steps: f64 = points.iter().map(|point| point.steps as f64).sum();
    (time > 0.0).then_some(steps / time)
}

/// Wakes the program now and then, because nobody says when a training begins. It ends with the
/// sender.
fn tick(bell: Bell) -> std::io::Result<Sender<()>> {
    let (keep, kept) = channel();
    Builder::new().name("lookout".into()).spawn(move || {
        while kept.recv_timeout(LOOK) == Err(RecvTimeoutError::Timeout) {
            bell.ring();
        }
    })?;
    Ok(keep)
}

/// The trainings of this user.
pub struct Trainings {
    folder: Option<Folder>,
    bell: Bell,
    /// Ends the thread that wakes the program when it is dropped.
    #[allow(dead_code, reason = "it only has to be there")]
    ticks: Option<Sender<()>>,
    /// Since somebody looked into the folder.
    since: Duration,
    /// Why nobody can look into it.
    problem: Option<String>,
    entries: Vec<Entry>,
    /// The chosen one, and which are seen.
    list: List,
    /// The row of the first that is seen.
    top: u16,
    /// The one that is shown as soon as it is there.
    wanted: Option<String>,
    /// The one that is shown, and its place.
    open: Option<(usize, View)>,
}

impl Trainings {
    /// Looks for the trainings of this user, and opens the one with this name.
    pub fn new(wanted: Option<String>, bell: &Bell) -> Result<Self, TuiError> {
        let impossible = |error: std::io::Error| {
            TuiError::Session(SessionError::Request(format!("Trainings cannot be found: {error}")))
        };
        let folder = Folder::of_user().map_err(impossible)?;
        // It is better to say this while the terminal is as before.
        folder.trainings().map_err(impossible)?;
        let ticks = tick(bell.clone()).map_err(impossible)?;
        let mut trainings = Self::of(Vec::new(), wanted, bell.clone());
        (trainings.folder, trainings.ticks) = (Some(folder), Some(ticks));
        trainings.look();
        Ok(trainings)
    }

    fn of(entries: Vec<Entry>, wanted: Option<String>, bell: Bell) -> Self {
        Self {
            folder: None,
            bell,
            ticks: None,
            since: Duration::ZERO,
            problem: None,
            entries,
            list: List::default(),
            top: 0,
            wanted,
            open: None,
        }
    }

    /// Attaches to those that are new, and again to those whose connection ended although their
    /// socket is there.
    fn look(&mut self) {
        self.since = Duration::ZERO;
        let Some(folder) = &self.folder else { return };
        let found = match folder.trainings() {
            Ok(found) => found,
            Err(error) => {
                self.problem = Some(error.to_string());
                return;
            }
        };
        self.problem = None;
        for entry in &mut self.entries {
            // One that crashed leaves its socket. This one is gone, and nobody knows how.
            if entry.is_cut && !found.contains(&entry.path) {
                (entry.is_cut, entry.watcher) = (false, None);
                entry.seen.end = Some(End::Nobody);
            }
        }
        for path in found {
            // One that ended took its socket away, so there is another training with the same
            // number of a process.
            let known = self
                .entries
                .iter()
                .position(|entry| entry.path == path && entry.seen.end != Some(End::Over));
            let live = self.entries.iter().filter(|entry| entry.seen.end.is_none()).count();
            let attached = match known.map(|place| &mut self.entries[place]) {
                Some(entry) if !entry.needs_another() => continue,
                Some(entry) if entry.is_cut || live < MOST => entry.attach(self.bell.clone()),
                None if live < MOST => {
                    let mut entry = Entry::new(path);
                    let attached = entry.attach(self.bell.clone());
                    if attached.is_ok() {
                        self.entries.push(entry);
                    }
                    attached
                }
                _ => continue,
            };
            if let Err(error) = attached {
                self.problem = Some(error.to_string());
            }
        }
    }

    /// Forgets those that were never there, and the oldest that are over if there are many.
    fn clean(&mut self) {
        let mut over = self.entries.iter().filter(|entry| entry.seen.end.is_some()).count();
        let mut place = 0;
        while place < self.entries.len() {
            let entry = &self.entries[place];
            let is_shown = self.open.as_ref().is_some_and(|(shown, _)| *shown == place);
            let is_nothing = entry.seen.end == Some(End::Nobody) && entry.seen.training.is_none();
            let is_over = entry.seen.end.is_some();
            if !is_shown && (is_nothing || is_over && over > MOST) {
                over -= 1;
                self.forget(place);
            } else {
                place += 1;
            }
        }
    }

    fn forget(&mut self, place: usize) {
        self.entries.remove(place);
        if place < self.list.at {
            self.list.at -= 1;
        }
        if let Some((shown, _)) = &mut self.open
            && place < *shown
        {
            *shown -= 1;
        }
    }

    fn open(&mut self, place: usize) {
        if let Some(entry) = self.entries.get(place)
            && entry.seen.training.is_some()
        {
            self.list.at = place;
            self.open = Some((place, View::new(self.bell.clone())));
        }
    }

    /// The list. Each row is a training.
    fn write(&mut self, paper: &mut Paper) {
        let Size { columns, rows } = paper.size();
        paper.text(1, 0, Ink::Strong, "Trainings on this machine");
        let own = hints(LIST).filter(|_| !self.entries.is_empty());
        paper.hints(rows - 1, own.chain(hints(COMMON)));
        let mut top = 2;
        let texts = [
            self.problem.as_ref().map(|problem| (problem.clone(), Ink::Bad)),
            self.wanted.as_ref().map(|name| {
                (format!("Waiting for a training that is called \"{name}\"."), Ink::Accent)
            }),
        ];
        for (text, ink) in texts.into_iter().flatten() {
            for line in wrap(&text, columns - 2, 4) {
                paper.text(1, top, ink, &line);
                top += 1;
            }
            top += 1;
        }
        if self.entries.is_empty() {
            for line in [
                "There are none now. This list shows them as soon as they begin.",
                "",
                "A training can be watched only if it says so. In Python:",
                "",
                "    broadcast = rustaerial.Broadcast(\"my training\")",
                "    broadcast.show(batch)",
                "",
                "The training of the tutorial does that with --watch:",
                "",
                "    python training/train.py training/hover.toml --watch",
            ] {
                paper.text(1, top, Ink::Text, line);
                top += 1;
            }
            return;
        }
        // The columns on the right are as wide as their numbers.
        let status = columns - 25;
        let ends = [status - 22, status - 12, status - 2];
        for (end, name) in ends.into_iter().zip(["envs", "steps/s", "return"]) {
            paper.text_before(end, top, Ink::Faint, name);
        }
        paper.text(3, top, Ink::Faint, "name");
        paper.text(status, top, Ink::Faint, "state");
        top += 1;
        self.top = top;
        for (row, place) in (top..).zip(self.list.seen(rows - 2 - top, self.entries.len())) {
            let entry = &self.entries[place];
            let is_chosen = place == self.list.at;
            let ink = if is_chosen { Ink::Chosen } else { Ink::Text };
            // Without colours, the mark tells which it is.
            paper.text(1, row, Ink::Accent, if is_chosen { ">" } else { " " });
            let points = &entry.seen.points;
            let envs = entry.seen.training.as_ref().map_or(0, |training| training.envs);
            let numbers = [
                count(envs as u64),
                whole(recent_speed(points)),
                fixed_or_dash(points.iter().rev().find_map(|point| point.mean_return), 2),
            ];
            paper.text(3, row, ink, &fit(&entry.title(), ends[0] - 13));
            for (end, number) in ends.into_iter().zip(numbers) {
                paper.text_before(end, row, Ink::Strong, &number);
            }
            let (text, ink) = entry.status();
            paper.text(status, row, ink, &text);
        }
        if let Some(End::Impossible(why)) =
            self.entries.get(self.list.at).and_then(|entry| entry.seen.end.as_ref())
        {
            paper.text(1, rows - 2, Ink::Bad, why);
        }
    }
}

impl Screen for Trainings {
    fn update(&mut self, elapsed: Duration) {
        self.since += elapsed;
        // The clock that wakes this is not exact.
        if self.since > LOOK * 9 / 10 {
            self.look();
        }
        for entry in &mut self.entries {
            entry.update(elapsed);
        }
        self.clean();
        if let Some(name) = &self.wanted
            && let Some(place) = self.entries.iter().position(|entry| entry.is_called(name))
        {
            self.wanted = None;
            self.open(place);
        }
        if let Some((place, view)) = &mut self.open {
            view.update(&mut self.entries[*place], elapsed);
        }
    }

    fn is_moving(&self) -> bool {
        self.open.as_ref().is_some_and(|(_, view)| view.is_moving())
    }

    fn press(&mut self, key: Key) -> bool {
        if let Some((place, view)) = &mut self.open {
            let entry = &mut self.entries[*place];
            if !view.is_typing() && find(VIEW, key) == Some(Action::Leave) && !view.hide() {
                entry.watch(None);
                self.open = None;
                return true;
            }
            return view.press(key, entry);
        }
        let Some(action) = find(LIST, key) else { return false };
        match action {
            Action::Move(to) => self.list.go(to, self.entries.len()),
            Action::Enter => self.open(self.list.at),
            _ => self.wanted = None,
        }
        true
    }

    fn paste(&mut self, text: &str) {
        if let Some((_, view)) = &mut self.open {
            view.paste(text);
        }
    }

    fn point(&mut self, [_, row]: [u16; 2], pointer: PointerKind) {
        match (&mut self.open, pointer) {
            (None, PointerKind::Wheel { y, .. }) if y != 0 => {
                self.list.go(if y < 0 { Move::Up } else { Move::Down }, self.entries.len());
            }
            (None, PointerKind::Down(PointerButton::Left)) => {
                let row = row.checked_sub(self.top);
                match row.and_then(|row| self.list.row_at(row, self.entries.len())) {
                    Some(place) if place == self.list.at => self.open(place),
                    Some(place) => self.list.at = place,
                    None => {}
                }
            }
            _ => {}
        }
    }

    fn node(&mut self, size: Size, theme: &Theme) -> Node {
        let mut back = Paper::new(size, theme);
        let mut layers = Vec::new();
        if let Some((place, view)) = &mut self.open {
            layers = view.layers(&self.entries[*place], size, theme);
        } else {
            self.write(&mut back);
        }
        Node::layers(0, back.node(1), layers)
    }

    fn help(&self) -> Vec<Section> {
        let mut help =
            vec![Section::new("The list of trainings", LIST), Section::new("A training", VIEW)];
        help.extend(Scene::help());
        help.push(Section::new("While you type", TYPING));
        help.push(Section::of_mouse(&[
            ("Click", "Choose a training; again, watch it"),
            ("Wheel", "Move in the list"),
        ]));
        help
    }

    fn close(self: Box<Self>) -> Result<(), TuiError> {
        Ok(())
    }
}

#[cfg(test)]
mod tests;
