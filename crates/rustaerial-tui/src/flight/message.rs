//! The first and the last line, and messages above the last one.

use rustaerial_live::Document;
use termite::Size;

use super::keys::{Action, PANELS, RUN};
use super::layout::Page;
use crate::keys::hints;
use crate::paper::{Paper, fixed, width};
use crate::shell::COMMON;
use crate::text::{fit, wrap};
use crate::theme::{Ink, Theme};

/// More lines of a message are cut off.
const MOST: usize = 8;
/// How to hide it.
const HINT: &str = "Esc hides";

/// What is open, and how its time goes.
pub fn head(document: &Document, paper: &mut Paper) {
    let is_looking_back = !document.timeline().is_live();
    let (state, ink) = match (document.is_running(), document.is_late()) {
        (true, true) => ("too slow for this speed", Ink::Warning),
        (true, false) => ("running", Ink::Good),
        _ if document.failure().is_some() => ("failed", Ink::Bad),
        _ => ("paused", Ink::Accent),
    };
    let timeline = document.timeline();
    let mut time = fixed(timeline.shown().time(), 2);
    if is_looking_back {
        time = format!("{time} of {}", fixed(timeline.end(), 2));
    }
    let clock = format!("{time} s  x{}", document.speed());
    let end = paper.size().columns.saturating_sub(1);
    paper.text_before(end, 0, Ink::Text, &clock);
    let title = match document.recording_name() {
        Some(name) => format!("{name} of {}", document.title),
        None => document.title.clone(),
    };
    let room = end.saturating_sub(width(&clock) + width(state) + 5);
    let end = paper.text(1, 0, Ink::Strong, &fit(&title, room));
    paper.text(end + 2, 0, ink, state);
}

/// The keys that are of most use on a page.
pub fn foot(page: Page, paper: &mut Paper) {
    let wanted: &[Action] = match page {
        Page::View | Page::Sensors => &[Action::Run, Action::Step(1), Action::Reset, Action::Wind],
        Page::Parts => &[Action::Run, Action::Enter, Action::Search],
        Page::Values => &[Action::Run, Action::Enter, Action::Plot, Action::Search],
    };
    let tables = RUN.iter().chain(PANELS);
    let own = tables
        .filter(|binding| wanted.contains(&binding.action) || binding.action == Action::NextPage);
    let own = own.filter_map(|binding| Some((*binding.keys.first()?, binding.hint?)));
    let own = own.map(|(key, word)| match (page, word) {
        (Page::Parts, "open, change") => (key, "open"),
        (Page::Values, "open, change") => (key, "change"),
        _ => (key, word),
    });
    paper.hints(0, own.chain(hints(COMMON)));
}

/// What people should read now, if there is something. It covers the end of the screen.
pub fn message<'t>(document: &Document, size: Size, theme: &'t Theme) -> Option<Paper<'t>> {
    let (text, ink) = if let Some(problem) = document.problem() {
        (problem.to_owned(), Ink::Bad)
    } else if let Some(done) = document.done() {
        (done.to_owned(), Ink::Good)
    } else {
        let (first, others) = document.warnings().split_first()?;
        let more = match others.len() {
            0 => String::new(),
            more => format!(" (and {more} more; `rustaerial check` shows all of them)"),
        };
        (format!("{first}{more}"), Ink::Warning)
    };
    Some(write_message(&text, ink, size, theme))
}

/// A message over the whole width of a terminal of this size, in as many lines as it needs.
pub fn write_message<'t>(text: &str, ink: Ink, size: Size, theme: &'t Theme) -> Paper<'t> {
    let room = size.columns.saturating_sub(width(HINT) + 4);
    let lines = wrap(text, room, MOST);
    let rows = u16::try_from(lines.len().max(1)).unwrap_or(1);
    let mut paper = Paper::new(Size::new(size.columns, rows), theme);
    for (row, line) in (0..).zip(&lines) {
        paper.text(1, row, ink, line);
    }
    paper.text_before(size.columns.saturating_sub(1), rows - 1, Ink::Faint, HINT);
    paper
}
