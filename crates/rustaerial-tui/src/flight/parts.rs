//! The tree of bodies, joints and so on.

use rustaerial_live::Document;
use rustaerial_live::document::kind_name;
use rustaerial_session::{Part, PartKind};

use crate::list::List;
use crate::list::Move;
use crate::paper::{Paper, width};
use crate::text::fit;
use crate::theme::Ink;

/// So many parts are shown at once. Of larger models, only the first bodies are open.
const FEW: usize = 200;

/// The tree with its open and closed parts. The chosen part belongs to the [`Document`].
#[derive(Debug, Default)]
pub struct Tree {
    /// The parts right below each part.
    below: Vec<Vec<usize>>,
    is_open: Vec<bool>,
    words: String,
    /// The parts that can be seen, and how deep they are.
    rows: Vec<(usize, usize)>,
    list: List,
    /// The part that was chosen last. Without one, no row stands out.
    chosen: Option<usize>,
}

impl Tree {
    pub fn new(parts: &[Part]) -> Self {
        let mut below = vec![Vec::new(); parts.len()];
        for (number, part) in parts.iter().enumerate() {
            if let Some(parent) = part.parent {
                below[parent].push(number);
            }
        }
        // What belongs to a body itself comes before the bodies that hang on it.
        for list in &mut below {
            list.sort_by_key(|part| parts[*part].kind == PartKind::Body);
        }
        let is_open = (0..parts.len()).map(|part| part == 0 || parts.len() <= FEW).collect();
        let mut tree = Self { below, is_open, ..Self::default() };
        tree.find_rows(parts);
        tree
    }

    /// Shows only the parts that have all these words in their name or kind, and those above
    /// them. Without words, all of them.
    pub fn search(&mut self, words: &str, parts: &[Part]) {
        if words != self.words {
            words.clone_into(&mut self.words);
            self.find_rows(parts);
            // The first that was meant, not what is above it.
            let words = lower_words(words);
            let is_meant = |(part, _): &(usize, usize)| has(&parts[*part], &words);
            self.list.at = self.rows.iter().position(is_meant).unwrap_or(0);
        }
    }

    pub fn words(&self) -> &str {
        &self.words
    }

    fn find_rows(&mut self, parts: &[Part]) {
        let words = lower_words(&self.words);
        let mut is_kept: Vec<bool> = parts.iter().map(|part| has(part, &words)).collect();
        // Each part comes after the one above it, so from the end each is seen in time.
        for (number, part) in parts.iter().enumerate().rev() {
            if let Some(parent) = part.parent {
                is_kept[parent] |= is_kept[number];
            }
        }
        self.rows.clear();
        // Not by recursion: a chain of bodies can be very long.
        let mut next = if parts.is_empty() { vec![] } else { vec![(0, 0)] };
        while let Some((part, depth)) = next.pop() {
            if !is_kept[part] {
                continue;
            }
            self.rows.push((part, depth));
            if self.is_open[part] || !words.is_empty() {
                next.extend(self.below[part].iter().rev().map(|part| (*part, depth + 1)));
            }
        }
    }

    /// Goes to a part that was chosen elsewhere, for example in the view.
    pub fn follow(&mut self, document: &Document) {
        let chosen = document.chosen();
        if chosen == self.chosen {
            return;
        }
        self.chosen = chosen;
        let Some(part) = chosen else { return };
        let parts = document.parts();
        let is_there = |tree: &Self| tree.rows.iter().position(|(other, _)| *other == part);
        if is_there(self).is_none() {
            self.words.clear();
            let mut above = parts[part].parent;
            while let Some(part) = above {
                self.is_open[part] = true;
                above = parts[part].parent;
            }
            self.find_rows(parts);
        }
        self.list.at = is_there(self).unwrap_or(0);
    }

    pub fn go(&mut self, to: Move, document: &mut Document) {
        // The first key only shows where one is.
        if self.chosen.is_some() || matches!(to, Move::First | Move::Last) {
            self.list.go(to, self.rows.len());
        }
        self.choose(document);
    }

    /// Chooses the part of the present row.
    pub fn choose(&mut self, document: &mut Document) {
        self.chosen = self.rows.get(self.list.at).map(|(part, _)| *part);
        document.choose(self.chosen);
    }

    /// Shows or hides what is below the chosen part.
    pub fn open_or_close(&mut self, parts: &[Part]) {
        if let Some(part) = self.chosen.filter(|_| self.words.is_empty()) {
            self.is_open[part] = !self.is_open[part];
            self.find_rows(parts);
        }
    }

    /// Chooses the part in this row of the panel. If it is chosen already, it opens or closes.
    pub fn click(&mut self, row: u16, document: &mut Document) {
        let at = row.checked_sub(1).and_then(|row| self.list.row_at(row, self.rows.len()));
        let Some(at) = at else { return };
        if self.chosen == Some(self.rows[at].0) {
            self.open_or_close(document.parts());
        } else {
            self.list.at = at;
            self.choose(document);
        }
    }

    pub fn write(&mut self, document: &Document, paper: &mut Paper, has_keys: bool) {
        let columns = paper.size().columns;
        let name = if self.words.is_empty() {
            format!("Parts ({})", document.parts().len())
        } else {
            format!("Parts: {}", self.words)
        };
        paper.title(&fit(&name, columns.saturating_sub(6)), has_keys);
        if self.rows.is_empty() {
            paper.text(1, 1, Ink::Faint, "No part has all these words.");
        }
        let seen = self.list.seen(paper.size().rows.saturating_sub(1), self.rows.len());
        for (row, (part, depth)) in (1..).zip(&self.rows[seen]) {
            let info = &document.parts()[*part];
            let kind = kind_name(info.kind);
            let mark = match (self.below[*part].is_empty(), self.is_open[*part]) {
                (true, _) => " ",
                (false, true) => "-",
                (false, false) => "+",
            };
            // Some room for the name is always left.
            let deepest = usize::from(columns / 3);
            let indent = " ".repeat((2 * depth).min(deepest));
            let room = columns.saturating_sub(width(kind) + 2);
            let text = fit(&format!("{indent} {mark} {}", info.name), room);
            let is_chosen = self.chosen == Some(*part);
            let ink = if is_chosen { Ink::Chosen } else { Ink::Text };
            let end = paper.text(0, row, ink, &text);
            if is_chosen {
                paper.text(end, row, ink, &" ".repeat(columns.saturating_sub(end).into()));
            }
            let ink = if is_chosen { ink } else { Ink::Faint };
            paper.text_before(columns.saturating_sub(1), row, ink, kind);
        }
    }
}

fn lower_words(text: &str) -> Vec<String> {
    text.split_whitespace().map(str::to_lowercase).collect()
}

fn has(part: &Part, words: &[String]) -> bool {
    let (name, kind) = (part.name.to_lowercase(), kind_name(part.kind));
    words.iter().all(|word| name.contains(word) || kind.contains(word.as_str()))
}
