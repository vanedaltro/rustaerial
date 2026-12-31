//! The keys of the 3D view. It has the letters h, j, k, l, i, o, f, a, v and m, small and
//! capital, and the arrows with Shift. All others belong to [`crate::flight::keys`].

use crate::keys::{Binding, Key};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Action {
    /// Turns the scene to the right and down, in small steps.
    Turn(i8, i8),
    /// Moves it in the same way.
    Pan(i8, i8),
    Closer,
    Farther,
    Follow,
    SeeAll,
    Marks,
    Kind,
}

const fn key(keys: &'static [Key], action: Action, does: &'static str) -> Binding<Action> {
    Binding { keys, action, does, hint: None }
}

pub const KEYS: &[Binding<Action>] = &[
    key(&[Key::Char('h'), Key::ShiftLeft], Action::Turn(-1, 0), "Turn to the left"),
    key(&[Key::Char('l'), Key::ShiftRight], Action::Turn(1, 0), "Turn to the right"),
    key(&[Key::Char('k'), Key::ShiftUp], Action::Turn(0, -1), "Turn up"),
    key(&[Key::Char('j'), Key::ShiftDown], Action::Turn(0, 1), "Turn down"),
    key(&[Key::Char('H')], Action::Pan(-1, 0), "Move to the left"),
    key(&[Key::Char('L')], Action::Pan(1, 0), "Move to the right"),
    key(&[Key::Char('K')], Action::Pan(0, -1), "Move up"),
    key(&[Key::Char('J')], Action::Pan(0, 1), "Move down"),
    key(&[Key::Char('i')], Action::Closer, "Closer"),
    key(&[Key::Char('o')], Action::Farther, "Farther"),
    key(&[Key::Char('f')], Action::Follow, "Follow the chosen body or the vehicle, or stop"),
    key(&[Key::Char('a')], Action::SeeAll, "See everything again"),
    key(&[Key::Char('m')], Action::Marks, "Show the trail, forces, torques and so on, one by one"),
    Binding {
        keys: &[Key::Char('v')],
        action: Action::Kind,
        does: "Show an image, lines, or lines of simple characters",
        hint: None,
    },
];
