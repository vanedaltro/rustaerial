//! A line of text that somebody types.

use crate::keys::{Binding, Key, find};
use crate::paper::{Paper, width};
use crate::text::{fit, letter_width};
use crate::theme::Ink;

/// What a key does while a text is typed.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Typing {
    Done,
    Leave,
    Left,
    Right,
    Start,
    End,
    Backspace,
    Delete,
    Clear,
}

const fn typing(keys: &'static [Key], action: Typing, does: &'static str) -> Binding<Typing> {
    Binding { keys, action, does, hint: None }
}

/// While a text is typed, all other keys are letters.
pub const TYPING: &[Binding<Typing>] = &[
    typing(&[Key::Enter], Typing::Done, "Take it"),
    typing(&[Key::Escape], Typing::Leave, "Leave everything as it was"),
    typing(&[Key::Left], Typing::Left, "One letter to the left"),
    typing(&[Key::Right], Typing::Right, "One letter to the right"),
    typing(&[Key::Home, Key::Ctrl('a')], Typing::Start, "To the first letter"),
    typing(&[Key::End, Key::Ctrl('e')], Typing::End, "Behind the last letter"),
    typing(&[Key::Backspace], Typing::Backspace, "Take away the letter before"),
    typing(&[Key::Delete], Typing::Delete, "Take away the letter there"),
    typing(&[Key::Ctrl('u')], Typing::Clear, "Take away everything"),
];

/// More bytes nobody types, but they can be pasted by mistake.
const MOST: usize = 4096;

/// What the text is for.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum Wanted {
    /// Words to look for among the parts.
    Part,
    /// Words to look for among the values.
    Value,
    /// What the value with this path becomes.
    Change(String),
    /// A path and what it becomes.
    Set,
    /// The number of an environment.
    Environment,
}

/// What became of a key.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Typed {
    /// The text may be another one.
    More,
    /// It is ready.
    Done,
    /// Nobody wants it any more.
    Left,
}

/// The line with its cursor.
#[derive(Clone, Debug)]
pub struct Prompt {
    pub wanted: Wanted,
    label: String,
    pub text: String,
    /// The byte before which the next letter comes.
    at: usize,
}

impl Prompt {
    /// Begins with a text, which can be changed.
    pub fn new(wanted: Wanted, label: String, text: String) -> Self {
        let at = text.len();
        Self { wanted, label, text, at }
    }

    pub fn press(&mut self, key: Key) -> Typed {
        let Some(action) = find(TYPING, key) else {
            if let Key::Char(letter) = key {
                self.insert(letter);
            }
            return Typed::More;
        };
        match action {
            Typing::Done => return Typed::Done,
            Typing::Leave => return Typed::Left,
            Typing::Left => self.at = self.before(),
            Typing::Right => self.at = self.after(),
            Typing::Start => self.at = 0,
            Typing::End => self.at = self.text.len(),
            Typing::Backspace => {
                let before = self.before();
                self.text.replace_range(before..self.at, "");
                self.at = before;
            }
            Typing::Delete => {
                let after = self.after();
                self.text.replace_range(self.at..after, "");
            }
            Typing::Clear => {
                self.text.clear();
                self.at = 0;
            }
        }
        Typed::More
    }

    /// Takes a text that was pasted. It is one line, whatever it was.
    pub fn paste(&mut self, text: &str) {
        for letter in text.chars() {
            if self.text.len() >= MOST {
                break;
            }
            self.insert(if letter.is_whitespace() { ' ' } else { letter });
        }
    }

    fn insert(&mut self, letter: char) {
        // More digits than any number of environments has.
        let (is_right, most) = match self.wanted {
            Wanted::Environment => (letter.is_ascii_digit(), 9),
            _ => (!letter.is_control(), MOST),
        };
        if is_right && self.text.len() + letter.len_utf8() <= most {
            self.text.insert(self.at, letter);
            self.at += letter.len_utf8();
        }
    }

    /// Where the letter before the cursor begins. Its accents go with it.
    fn before(&self) -> usize {
        let mut letters = self.text[..self.at].char_indices().rev();
        letters.find(|(_, letter)| letter_width(*letter) > 0).map_or(0, |(at, _)| at)
    }

    /// Where the letter at the cursor ends.
    fn after(&self) -> usize {
        let mut letters = self.text[self.at..].char_indices().skip(1);
        let next = letters.find(|(_, letter)| letter_width(*letter) > 0);
        next.map_or(self.text.len(), |(at, _)| self.at + at)
    }

    /// Fills a row. If the text is too long, the part around the cursor is seen.
    pub fn write(&self, paper: &mut Paper, row: u16) {
        let columns = paper.size().columns;
        let end = if width(&self.label) + 40 < columns { "Enter, Esc" } else { "" };
        paper.text_before(columns.saturating_sub(1), row, Ink::Faint, end);
        let start = paper.text(1, row, Ink::Accent, &fit(&self.label, columns / 2)) + 1;
        // One column is for the cursor behind the end.
        let room = columns.saturating_sub(start + width(end) + 3);
        let (mut used, mut from) = (0, self.at);
        for (at, letter) in self.text[..self.at].char_indices().rev() {
            used += letter_width(letter);
            if used > room {
                break;
            }
            from = at;
        }
        let place = paper.text(start, row, Ink::Text, &self.text[from..self.at]);
        let under = &self.text[self.at..self.after()];
        let under = if under.is_empty() { " " } else { under };
        let behind = paper.text(place, row, Ink::Chosen, under);
        let left = (start + room + 1).saturating_sub(behind);
        paper.text(behind, row, Ink::Text, &fit(&self.text[self.after()..], left));
    }
}

#[cfg(test)]
mod tests {
    use termite::Size;

    use super::*;
    use crate::testing::{lines, theme};

    fn prompt(text: &str) -> Prompt {
        Prompt::new(Wanted::Set, "Set".into(), text.into())
    }

    fn shown(prompt: &Prompt, columns: u16) -> String {
        let theme = theme();
        let size = Size::new(columns, 1);
        let mut paper = Paper::new(size, &theme);
        prompt.write(&mut paper, 0);
        lines(paper.node(0), size).remove(0)
    }

    #[test]
    fn a_line_is_typed_and_corrected() {
        let mut line = prompt("");
        for key in "a=1".chars().map(Key::Char).chain([Key::Left, Key::Backspace, Key::Char(':')]) {
            assert_eq!(line.press(key), Typed::More);
        }
        assert_eq!(line.text, "a:1");
        for key in [Key::Home, Key::Delete, Key::End, Key::Right, Key::Char('?'), Key::Tab] {
            line.press(key);
        }
        assert_eq!(line.text, ":1?");
        line.press(Key::Ctrl('u'));
        line.press(Key::Backspace);
        line.press(Key::Delete);
        line.press(Key::Left);
        assert_eq!(line.text, "");
        assert_eq!([line.press(Key::Enter), line.press(Key::Escape)], [Typed::Done, Typed::Left]);
    }

    #[test]
    fn an_accent_goes_with_its_letter() {
        let mut line = prompt("機e\u{301}");
        line.press(Key::Left);
        line.press(Key::Delete);
        assert_eq!(line.text, "機");
        line.press(Key::Backspace);
        assert_eq!(line.text, "");
    }

    #[test]
    fn what_is_pasted_is_one_line_and_not_endless() {
        let mut line = prompt("");
        line.paste("1 2\r\n3\x1b[2J");
        assert_eq!(line.text, "1 2  3[2J");
        line.paste(&"機".repeat(1_000_000));
        assert!(line.text.len() <= MOST);
        assert!(shown(&line, 80).contains("機"));
    }

    #[test]
    fn the_cursor_is_always_seen() {
        let mut line = prompt(&format!("first{}last", " 機".repeat(200)));
        assert!(shown(&line, 80).contains("機last"), "{}", shown(&line, 80));
        assert!(shown(&line, 80).ends_with("Enter, Esc "));
        line.press(Key::Home);
        assert!(shown(&line, 80).contains("Set first 機"));
        for columns in 0..30 {
            shown(&line, columns);
        }
    }
}
