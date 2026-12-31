//! The keys for trainings. Those of the scene are in [`crate::scene::keys`], and those of every
//! screen in [`crate::shell::COMMON`]. No key is in two of them.

use crate::keys::{Binding, Key};
use crate::list::Move;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Action {
    Move(Move),
    Enter,
    Leave,
    OtherPage,
    EnvBefore,
    EnvAfter,
    Env,
    Span,
}

const fn key(
    keys: &'static [Key],
    action: Action,
    does: &'static str,
    hint: Option<&'static str>,
) -> Binding<Action> {
    Binding { keys, action, does, hint }
}

/// In the list.
pub const LIST: &[Binding<Action>] = &[
    key(&[Key::Up], Action::Move(Move::Up), "The training above", None),
    key(&[Key::Down], Action::Move(Move::Down), "The training below", None),
    key(&[Key::PageUp], Action::Move(Move::PageUp), "Up by a page", None),
    key(&[Key::PageDown], Action::Move(Move::PageDown), "Down by a page", None),
    key(&[Key::Enter], Action::Enter, "Watch it", Some("watch")),
    key(&[Key::Escape], Action::Leave, "No longer wait for the one that was named", None),
];

/// With one training.
pub const VIEW: &[Binding<Action>] = &[
    key(
        &[Key::Tab, Key::BackTab],
        Action::OtherPage,
        "Change between the numbers and an environment",
        Some("numbers or environment"),
    ),
    key(&[Key::Left], Action::EnvBefore, "Watch the environment before", None),
    key(&[Key::Right], Action::EnvAfter, "Watch the next environment", None),
    key(&[Key::Char('e')], Action::Env, "Watch the environment with a number", Some("another")),
    key(&[Key::Up], Action::Move(Move::Up), "The plot before", None),
    key(&[Key::Down], Action::Move(Move::Down), "The next plot", None),
    key(&[Key::Char('t')], Action::Span, "How much time the plots of an episode show", None),
    key(&[Key::Escape], Action::Leave, "Hide a message, or go back to the list", Some("list")),
];
