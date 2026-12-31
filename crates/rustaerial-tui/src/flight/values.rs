//! The values of the model, to look for, plot and change.

use rustaerial_live::Document;
use rustaerial_live::document::Row;
use rustaerial_session::When;

use crate::list::List;
use crate::list::Move;
use crate::paper::{Paper, width};
use crate::text::{fit, fit_end, wrap};
use crate::theme::Ink;

/// The rows at the end of the panel, about the chosen value.
const DETAILS: u16 = 4;
/// Room for a unit and a gap before it.
const UNIT: u16 = 8;

/// The list of the values that were found.
#[derive(Debug, Default)]
pub struct Values {
    found: Vec<usize>,
    /// What they were found for: the chosen part, the words, and the recording.
    found_for: Option<(Option<usize>, String, bool)>,
    words: String,
    list: List,
}

impl Values {
    pub fn search(&mut self, words: &str) {
        words.clone_into(&mut self.words);
    }

    pub fn words(&self) -> &str {
        &self.words
    }

    /// Looks again if something else is wanted. In a large model this takes a while, so it is
    /// not done for each picture.
    fn find(&mut self, document: &Document) {
        let is_recorded = document.recording_name().is_some();
        let wanted = (document.chosen(), self.words.clone(), is_recorded);
        if self.found_for.as_ref() != Some(&wanted) {
            self.found = document.search(&self.words);
            self.found_for = Some(wanted);
            self.list = List::default();
        }
    }

    /// The chosen value.
    pub fn chosen(&mut self, document: &Document) -> Option<usize> {
        self.find(document);
        self.found.get(self.list.at).copied()
    }

    pub fn go(&mut self, to: Move, document: &Document) {
        self.find(document);
        self.list.go(to, self.found.len());
    }

    /// Chooses the value in this row of the panel. Returns whether it was chosen before.
    pub fn click(&mut self, row: u16, document: &Document) -> bool {
        self.find(document);
        let at = row.checked_sub(1).and_then(|row| self.list.row_at(row, self.found.len()));
        let was_chosen = at == Some(self.list.at);
        self.list.at = at.unwrap_or(self.list.at);
        was_chosen
    }

    pub fn write(&mut self, document: &mut Document, paper: &mut Paper, has_keys: bool) {
        self.find(document);
        let size = paper.size();
        let part = document.chosen().map(|part| document.parts()[part].clone());
        let count = self.found.len();
        let name = match &part {
            _ if !self.words.is_empty() => format!("Values ({count}): {}", self.words),
            Some(part) => format!("Values ({count}) of {}", part.name),
            None => format!("Values ({count})"),
        };
        paper.title(&fit(&name, size.columns.saturating_sub(6)), has_keys);
        if self.found.is_empty() {
            let text =
                if self.words.is_empty() { "It has none." } else { "None has all these words." };
            paper.text(1, 1, Ink::Faint, text);
            return;
        }
        // Below the chosen part, its own name says nothing new.
        let prefix = part.filter(|_| self.words.is_empty()).map(|part| part.path + "/");
        let seen = self.list.seen(size.rows.saturating_sub(1 + DETAILS), count);
        for (row, at) in (1..).zip(seen) {
            let Some(value) = document.row(self.found[at]) else { continue };
            let is_chosen = has_keys && at == self.list.at;
            let is_plotted = document.plots.has(&value.info);
            write_row(&value, prefix.as_deref(), [is_chosen, is_plotted], paper, row);
        }
        self.write_details(document, paper, size.rows.saturating_sub(DETAILS));
    }

    /// More about the chosen value, with all its digits.
    fn write_details(&self, document: &mut Document, paper: &mut Paper, row: u16) {
        let Some(value) = self.found.get(self.list.at).copied() else { return };
        let Some(info) = document.info(value).cloned() else { return };
        let room = paper.size().columns.saturating_sub(2);
        paper.text(1, row, Ink::Strong, &fit_end(&info.path, room));
        let when = match info.change {
            When::Always => "",
            When::AtStart => " (only at the start)",
            When::Never => " (read only)",
        };
        let about = wrap(&format!("{}{when}", info.description), room, 2);
        for (row, line) in (row + 1..).zip(&about) {
            paper.text(1, row, Ink::Faint, line);
        }
        let exact = document.exact_text(value).unwrap_or_else(|| "not recorded".into());
        paper.text(1, row + 3, Ink::Text, &fit(&format!("= {exact} {}", unit(info.unit)), room));
    }
}

/// The unit of a value as people want to read it.
pub fn unit(unit: &str) -> &str {
    if unit == "1" { "" } else { unit }
}

fn write_row(
    value: &Row,
    prefix: Option<&str>,
    [is_chosen, is_plotted]: [bool; 2],
    paper: &mut Paper,
    row: u16,
) {
    let columns = paper.size().columns;
    let ink = |ink| if is_chosen { Ink::Chosen } else { ink };
    if is_chosen {
        paper.text(0, row, Ink::Chosen, &" ".repeat(columns.into()));
    }
    if is_plotted {
        paper.text(0, row, ink(Ink::Accent), "*");
    }
    let end = columns.saturating_sub(UNIT);
    paper.text(end + 1, row, ink(Ink::Faint), &fit(unit(value.info.unit), UNIT - 1));
    // The path has at least a third.
    let text = fit(&value.text, end - end / 3);
    paper.text_before(end, row, ink(if value.can_change { Ink::Text } else { Ink::Faint }), &text);
    let path = prefix.and_then(|prefix| value.info.path.strip_prefix(prefix));
    let path = path.unwrap_or(&value.info.path);
    let room = end.saturating_sub(width(&text) + 2);
    paper.text(1, row, ink(Ink::Text), &fit_end(path, room));
}

/// Why a value cannot be changed now, if it cannot.
pub fn refusal(value: &Row, is_recorded: bool) -> Option<String> {
    if value.can_change {
        return None;
    }
    let path = &value.info.path;
    Some(match value.info.change {
        _ if is_recorded => "Nothing in a recording can be changed.".into(),
        When::Never => format!("{path} follows from other values and cannot be changed."),
        _ => format!("{path} can only be changed before the first step. Press r to go there."),
    })
}
