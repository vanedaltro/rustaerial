//! What is around every screen: the keys that work everywhere, the help, and what a terminal
//! that is too small shows.

use std::time::Duration;

use termite::{Node, PointerKind, Size};

use crate::TuiError;
use crate::keys::{Binding, Key, Section, find};
use crate::paper::{Paper, width};
use crate::screen::{SMALLEST, Screen};
use crate::theme::{Ink, Theme};

/// What a key asks of the program around the screens.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Next {
    /// Go on, and draw again.
    GoOn,
    /// Give the terminal back for a while, like other programs do at Ctrl+Z.
    Suspend,
    /// Send everything again, because something else wrote into the terminal.
    Redraw,
    /// End.
    Quit,
}

#[derive(Clone, Copy, Debug)]
pub enum Common {
    Help,
    Look,
    Do(Next),
}

/// The keys that every screen has. A screen cannot use them for something else.
pub const COMMON: &[Binding<Common>] = &[
    Binding {
        keys: &[Key::Char('?'), Key::Function(1)],
        action: Common::Help,
        does: "Show or leave this help",
        hint: Some("help"),
    },
    Binding {
        keys: &[Key::Char('T')],
        action: Common::Look,
        does: "Use other colours",
        hint: None,
    },
    Binding {
        keys: &[Key::Ctrl('l')],
        action: Common::Do(Next::Redraw),
        does: "Draw everything again",
        hint: None,
    },
    // On Windows no program can be stopped like this.
    #[cfg(unix)]
    Binding {
        keys: &[Key::Ctrl('z')],
        action: Common::Do(Next::Suspend),
        does: "Go back to the shell; `fg` returns",
        hint: None,
    },
    Binding {
        keys: &[Key::Char('q'), Key::Ctrl('c')],
        action: Common::Do(Next::Quit),
        does: "End",
        hint: Some("quit"),
    },
];

/// A screen with all that is around it.
pub struct Shell {
    screen: Box<dyn Screen>,
    pub theme: Theme,
    /// The first line of the help that is shown, if it is open.
    help: Option<usize>,
    /// How many lines of the help fit, and how many there are.
    help_lines: [usize; 2],
    /// The terminal shows neither the screen nor the help, so they get no keys.
    is_too_small: bool,
}

impl Shell {
    pub fn new(screen: Box<dyn Screen>, theme: Theme) -> Self {
        Self { screen, theme, help: None, help_lines: [1, 0], is_too_small: false }
    }

    pub fn update(&mut self, elapsed: Duration) {
        self.screen.update(elapsed);
    }

    pub fn is_moving(&self) -> bool {
        self.help.is_none() && self.screen.is_moving()
    }

    pub fn press(&mut self, key: Key) -> Next {
        // Always, so that nobody is ever caught in here.
        if key == Key::Ctrl('c') {
            return Next::Quit;
        }
        if self.is_too_small {
            return match find(COMMON, key) {
                Some(Common::Do(next)) => next,
                _ => Next::GoOn,
            };
        }
        if let Some(line) = &mut self.help {
            let page = self.help_lines[0].max(1);
            match key {
                Key::Up => *line = line.saturating_sub(1),
                Key::Down => *line += 1,
                Key::PageUp => *line = line.saturating_sub(page),
                Key::PageDown | Key::Char(' ') => *line += page,
                Key::Home => *line = 0,
                Key::End => *line = self.help_lines[1],
                Key::Escape | Key::Char('q') => self.help = None,
                _ => return self.press_common(key),
            }
            return Next::GoOn;
        }
        if self.screen.press(key) { Next::GoOn } else { self.press_common(key) }
    }

    fn press_common(&mut self, key: Key) -> Next {
        match find(COMMON, key) {
            Some(Common::Help) => self.help = if self.help.is_some() { None } else { Some(0) },
            Some(Common::Look) => self.theme = self.theme.next(),
            Some(Common::Do(next)) => return next,
            None => {}
        }
        Next::GoOn
    }

    pub fn paste(&mut self, text: &str) {
        if self.help.is_none() && !self.is_too_small {
            self.screen.paste(text);
        }
    }

    pub fn point(&mut self, at: [u16; 2], pointer: PointerKind) {
        if self.is_too_small {
            return;
        }
        match (&mut self.help, pointer) {
            (None, _) => self.screen.point(at, pointer),
            (Some(line), PointerKind::Wheel { y, .. }) => {
                *line = line.saturating_add_signed(y.into());
            }
            _ => {}
        }
    }

    pub fn node(&mut self, size: Size) -> Node {
        self.is_too_small = size.columns < SMALLEST.columns || size.rows < SMALLEST.rows;
        if self.is_too_small {
            too_small(size, &self.theme)
        } else if self.help.is_some() {
            self.help(size)
        } else {
            self.screen.node(size, &self.theme)
        }
    }

    pub fn close(self) -> Result<(), TuiError> {
        self.screen.close()
    }

    fn help(&mut self, size: Size) -> Node {
        let mut sections = self.screen.help();
        sections.push(Section::new("Everywhere", COMMON));
        let names = sections.iter().flat_map(|section| &section.lines);
        let indent = names.map(|(keys, _)| width(keys)).max().unwrap_or(0) + 4;

        let mut lines = Vec::new();
        for section in &sections {
            if !lines.is_empty() {
                lines.push((None, ""));
            }
            lines.push((None, section.title));
            lines.extend(section.lines.iter().map(|(keys, does)| (Some(keys), *does)));
        }
        let room = usize::from(size.rows.saturating_sub(3));
        let first = self.help.unwrap_or(0).min(lines.len().saturating_sub(room));
        self.help = Some(first);
        self.help_lines = [room, lines.len()];

        let mut paper = Paper::new(size, &self.theme);
        paper.title("Keys", false);
        for (row, (keys, text)) in (2..size.rows - 1).zip(&lines[first..]) {
            match keys {
                Some(keys) => {
                    paper.text(2, row, Ink::Accent, keys);
                    paper.text(indent, row, Ink::Text, text);
                }
                None => {
                    paper.text(2, row, Ink::Strong, text);
                }
            }
        }
        let more = if first + room < lines.len() { "Down for more, " } else { "" };
        paper.text(2, size.rows - 1, Ink::Faint, &format!("{more}Esc to go back"));
        paper.node(0)
    }
}

/// The simulation goes on, and the screen comes back when the terminal is larger.
fn too_small(size: Size, theme: &Theme) -> Node {
    let mut paper = Paper::new(size, theme);
    let Size { columns, rows } = SMALLEST;
    let lines = [
        "Too small".to_owned(),
        format!("Needs {columns} by {rows},"),
        format!("has {} by {}.", size.columns, size.rows),
        "q ends".to_owned(),
    ];
    for (row, line) in (0..).zip(&lines) {
        paper.text(0, row, Ink::Text, line);
    }
    paper.node(0)
}

#[cfg(test)]
mod tests {
    use std::cell::RefCell;
    use std::rc::Rc;

    use super::*;
    use crate::testing::{lines, theme};

    /// Takes the letter x, and notes what it gets.
    #[derive(Clone, Default)]
    struct Probe(Rc<RefCell<Vec<String>>>);

    impl Screen for Probe {
        fn update(&mut self, _: Duration) {}

        fn is_moving(&self) -> bool {
            true
        }

        fn press(&mut self, key: Key) -> bool {
            self.0.borrow_mut().push(key.to_string());
            key == Key::Char('x')
        }

        fn paste(&mut self, text: &str) {
            self.0.borrow_mut().push(text.to_owned());
        }

        fn node(&mut self, size: Size, theme: &Theme) -> Node {
            let mut paper = Paper::new(size, theme);
            paper.text(0, 0, Ink::Text, "the screen");
            paper.node(0)
        }

        fn help(&self) -> Vec<Section> {
            let lines = (0..30).map(|number| (format!("F{number}"), "Do it")).collect();
            vec![Section { title: "Many", lines }]
        }

        fn close(self: Box<Self>) -> Result<(), TuiError> {
            Ok(())
        }
    }

    fn shell() -> (Shell, Probe) {
        let probe = Probe::default();
        (Shell::new(Box::new(probe.clone()), theme()), probe)
    }

    #[test]
    fn keys_go_to_the_screen_first() {
        let (mut shell, probe) = shell();
        assert_eq!(shell.press(Key::Char('x')), Next::GoOn);
        assert_eq!(shell.press(Key::Char('q')), Next::Quit);
        assert_eq!(shell.press(Key::Ctrl('l')), Next::Redraw);
        assert_eq!(shell.press(Key::Ctrl('c')), Next::Quit);
        assert_eq!(*probe.0.borrow(), ["x", "q", "Ctrl+L"]);
    }

    #[test]
    fn the_help_has_all_keys_and_keeps_others_from_the_screen() {
        let (mut shell, probe) = shell();
        shell.press(Key::Char('?'));
        probe.0.borrow_mut().clear();
        let small = lines(shell.node(SMALLEST), SMALLEST);
        assert!(small[2].contains("Many") && small[23].contains("Down for more"), "{small:?}");
        shell.press(Key::End);
        let end = lines(shell.node(SMALLEST), SMALLEST);
        assert!(end[22].contains("End") && end[23].starts_with("  Esc"), "{end:?}");
        // One line back from the end is one line, however far down was asked for.
        shell.press(Key::Down);
        shell.node(SMALLEST);
        shell.press(Key::Up);
        assert!(lines(shell.node(SMALLEST), SMALLEST)[23].contains("Down for more"));
        shell.paste("text");
        shell.press(Key::Char('x'));
        assert_eq!(shell.press(Key::Char('q')), Next::GoOn);
        assert!(probe.0.borrow().is_empty());
        assert!(lines(shell.node(SMALLEST), SMALLEST)[0].starts_with("the screen"));
    }

    /// What is not seen gets no keys, and what the words say is true.
    #[test]
    fn a_small_terminal_only_ends() {
        let small = Size::new(60, 20);
        for has_help in [false, true] {
            let (mut shell, probe) = shell();
            if has_help {
                shell.press(Key::Char('?'));
            }
            probe.0.borrow_mut().clear();
            shell.node(small);
            shell.paste("text");
            shell.point([1, 1], PointerKind::Wheel { x: 0, y: 1 });
            for key in [Key::Char('x'), Key::Char(' '), Key::Escape, Key::Char('?')] {
                assert_eq!(shell.press(key), Next::GoOn);
            }
            assert_eq!(shell.press(Key::Ctrl('l')), Next::Redraw);
            assert_eq!(shell.press(Key::Char('q')), Next::Quit);
            assert_eq!(shell.press(Key::Ctrl('c')), Next::Quit);
            assert!(probe.0.borrow().is_empty());
            let title = if has_help { "Keys" } else { "the screen" };
            let shown = lines(shell.node(SMALLEST), SMALLEST);
            assert!(shown[0].contains(title), "{shown:?}");
            assert_eq!(shell.press(Key::Char('x')), Next::GoOn);
            assert_eq!(probe.0.borrow().is_empty(), has_help);
        }
    }

    #[test]
    fn a_small_terminal_says_so_until_it_grows() {
        let (mut shell, _) = shell();
        for size in [Size::new(79, 24), Size::new(80, 23)] {
            let text = lines(shell.node(size), size).join("\n");
            assert!(text.contains("Needs 80 by 24"), "{text}");
        }
        for size in [Size::new(1, 1), Size::new(300, 1), Size::new(1, 300)] {
            lines(shell.node(size), size);
        }
        assert!(lines(shell.node(SMALLEST), SMALLEST)[0].starts_with("the screen"));
    }
}
