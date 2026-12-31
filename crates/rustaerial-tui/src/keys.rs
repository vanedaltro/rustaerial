//! Keys, and what they mean. The tables of the screens are also what the help shows, so that
//! it is always right.

use std::fmt::{self, Display, Formatter};

use termite::{InteractionInput, KeyPhase, KeySymbol};

/// A key as a terminal can tell it. Terminals hear only of presses, so there is no way to know
/// how long one is held.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Key {
    /// A letter or sign. Capital letters are signs of their own.
    Char(char),
    /// A letter with Ctrl.
    Ctrl(char),
    Enter,
    Escape,
    Tab,
    BackTab,
    Backspace,
    Delete,
    Up,
    Down,
    Left,
    Right,
    ShiftUp,
    ShiftDown,
    ShiftLeft,
    ShiftRight,
    PageUp,
    PageDown,
    Home,
    End,
    Function(u8),
}

impl Key {
    /// The key of an input, if it is one that this app knows and it goes down.
    pub fn from_input(input: &InteractionInput) -> Option<Self> {
        let InteractionInput::Key { key, phase, modifiers } = input else { return None };
        let is_command = modifiers.alt || modifiers.super_key || modifiers.meta || modifiers.hyper;
        if *phase == KeyPhase::Release || is_command {
            return None;
        }
        let shifted = |with, without| if modifiers.shift { with } else { without };
        Some(match key {
            KeySymbol::Character(letter) if modifiers.control => {
                Self::Ctrl(letter.to_ascii_lowercase())
            }
            KeySymbol::Character(letter) => Self::Char(*letter),
            KeySymbol::Enter => Self::Enter,
            KeySymbol::Escape => Self::Escape,
            KeySymbol::Tab => shifted(Self::BackTab, Self::Tab),
            KeySymbol::Backspace => Self::Backspace,
            KeySymbol::Delete => Self::Delete,
            KeySymbol::Up => shifted(Self::ShiftUp, Self::Up),
            KeySymbol::Down => shifted(Self::ShiftDown, Self::Down),
            KeySymbol::Left => shifted(Self::ShiftLeft, Self::Left),
            KeySymbol::Right => shifted(Self::ShiftRight, Self::Right),
            KeySymbol::PageUp => Self::PageUp,
            KeySymbol::PageDown => Self::PageDown,
            KeySymbol::Home => Self::Home,
            KeySymbol::End => Self::End,
            KeySymbol::Function(number) => Self::Function(*number),
            _ => return None,
        })
    }
}

/// The name of the key for people. Without arrows as signs, which are two columns wide in some
/// terminals.
impl Display for Key {
    fn fmt(&self, f: &mut Formatter<'_>) -> fmt::Result {
        f.write_str(match self {
            Self::Char(' ') => "Space",
            Self::Char(letter) => return write!(f, "{letter}"),
            Self::Ctrl(letter) => return write!(f, "Ctrl+{}", letter.to_ascii_uppercase()),
            Self::Function(number) => return write!(f, "F{number}"),
            Self::Enter => "Enter",
            Self::Escape => "Esc",
            Self::Tab => "Tab",
            Self::BackTab => "Shift+Tab",
            Self::Backspace => "Backspace",
            Self::Delete => "Delete",
            Self::Up => "Up",
            Self::Down => "Down",
            Self::Left => "Left",
            Self::Right => "Right",
            Self::ShiftUp => "Shift+Up",
            Self::ShiftDown => "Shift+Down",
            Self::ShiftLeft => "Shift+Left",
            Self::ShiftRight => "Shift+Right",
            Self::PageUp => "PageUp",
            Self::PageDown => "PageDown",
            Self::Home => "Home",
            Self::End => "End",
        })
    }
}

/// Some keys with the same meaning.
#[derive(Clone, Copy, Debug)]
pub struct Binding<A: 'static> {
    /// The keys. The first is the one that the last line shows.
    pub keys: &'static [Key],
    /// What they do, for the program.
    pub action: A,
    /// What they do, for the help.
    pub does: &'static str,
    /// The same in a word or two for the last line of the terminal, if it is worth the room.
    pub hint: Option<&'static str>,
}

/// What a key means in a table.
pub fn find<A: Copy>(table: &[Binding<A>], key: Key) -> Option<A> {
    table.iter().find(|binding| binding.keys.contains(&key)).map(|binding| binding.action)
}

/// A part of the help.
#[derive(Clone, Debug)]
pub struct Section {
    /// What its keys are about.
    pub title: &'static str,
    /// The keys, and what they do.
    pub lines: Vec<(String, &'static str)>,
}

impl Section {
    /// The part of the help about a table.
    pub fn new<A>(title: &'static str, table: &[Binding<A>]) -> Self {
        let names =
            |keys: &[Key]| keys.iter().map(ToString::to_string).collect::<Vec<_>>().join(", ");
        let lines = table.iter().map(|binding| (names(binding.keys), binding.does)).collect();
        Self { title, lines }
    }

    /// The part about the mouse.
    pub fn of_mouse(lines: &[(&str, &'static str)]) -> Self {
        let lines = lines.iter().map(|(what, does)| ((*what).to_owned(), *does)).collect();
        Self { title: "Mouse", lines }
    }
}

/// The keys and words for the last line of the terminal.
pub fn hints<A>(table: &'static [Binding<A>]) -> impl Iterator<Item = (Key, &'static str)> {
    table.iter().filter_map(|binding| Some((*binding.keys.first()?, binding.hint?)))
}

#[cfg(test)]
mod tests {
    use termite::Modifiers;

    use super::*;

    fn key(symbol: KeySymbol, modifiers: Modifiers) -> Option<Key> {
        Key::from_input(&InteractionInput::Key { key: symbol, phase: KeyPhase::Press, modifiers })
    }

    #[test]
    fn keys_come_as_terminals_send_them() {
        let none = Modifiers::NONE;
        assert_eq!(key(KeySymbol::Character('q'), none), Some(Key::Char('q')));
        assert_eq!(key(KeySymbol::Character('Q'), Modifiers::SHIFT), Some(Key::Char('Q')));
        assert_eq!(key(KeySymbol::Character('C'), Modifiers::CONTROL), Some(Key::Ctrl('c')));
        assert_eq!(key(KeySymbol::Tab, Modifiers::SHIFT), Some(Key::BackTab));
        assert_eq!(key(KeySymbol::Left, Modifiers::SHIFT), Some(Key::ShiftLeft));
        // A command of the system or of the terminal is not the letter.
        assert_eq!(key(KeySymbol::Character('q'), Modifiers::SUPER), None);
        assert_eq!(key(KeySymbol::Character('q'), Modifiers::ALT), None);
        let release = InteractionInput::Key {
            key: KeySymbol::Enter,
            phase: KeyPhase::Release,
            modifiers: none,
        };
        assert_eq!(Key::from_input(&release), None);
    }

    #[test]
    fn a_table_finds_its_keys_and_explains_them() {
        const TABLE: &[Binding<u8>] = &[
            Binding {
                keys: &[Key::Char(' '), Key::Function(5)],
                action: 1,
                does: "Run",
                hint: Some("run"),
            },
            Binding { keys: &[Key::Ctrl('r')], action: 2, does: "Record", hint: None },
        ];
        assert_eq!(find(TABLE, Key::Function(5)), Some(1));
        assert_eq!(find(TABLE, Key::Char('x')), None);
        let section = Section::new("Run", TABLE);
        assert_eq!(section.lines, [("Space, F5".into(), "Run"), ("Ctrl+R".into(), "Record")]);
        assert_eq!(hints(TABLE).collect::<Vec<_>>(), [(Key::Char(' '), "run")]);
    }
}
