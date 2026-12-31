//! The keys of the flight screen. Those of the scene are in [`crate::scene::keys`], and those
//! of every screen in [`crate::shell::COMMON`]. No key is in two of them.

use crate::keys::{Binding, Key};
use crate::list::Move;

use super::fly::Way;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Action {
    Run,
    /// Makes steps, or goes forward by moments when an earlier one is shown.
    Step(u32),
    /// Goes back by moments.
    Back(u32),
    Reset,
    Slower,
    Faster,
    Wind,
    Set,
    /// Lets the autopilot fly, or no longer.
    Hover,
    /// Changes a speed that the autopilot shall have, by so many steps.
    Course((Way, i8)),
    /// Sets all of them to zero.
    Stop,
    Earlier,
    Later,
    Start,
    Now,
    NextPage,
    LastPage,
    Search,
    Move(Move),
    Enter,
    Plot,
    Span,
    Leave,
}

const fn key(keys: &'static [Key], action: Action, does: &'static str) -> Binding<Action> {
    Binding { keys, action, does, hint: None }
}

const fn hinted(
    keys: &'static [Key],
    action: Action,
    does: &'static str,
    hint: &'static str,
) -> Binding<Action> {
    Binding { keys, action, does, hint: Some(hint) }
}

/// The simulation.
pub const RUN: &[Binding<Action>] = &[
    hinted(&[Key::Char(' ')], Action::Run, "Run or pause", "run or pause"),
    hinted(&[Key::Char('.')], Action::Step(1), "Make one step and pause", "step"),
    key(&[Key::Char('>')], Action::Step(100), "Make 100 steps and pause"),
    hinted(&[Key::Char('r')], Action::Reset, "Go back to the start", "reset"),
    key(&[Key::Char('-')], Action::Slower, "Slower"),
    key(&[Key::Char('+'), Key::Char('=')], Action::Faster, "Faster"),
    hinted(&[Key::Char('w')], Action::Wind, "Change the wind", "wind"),
    key(&[Key::Char('s')], Action::Set, "Set values by path=value, where * is any name"),
];

/// The autopilot. The numbers are where the arrows are on a number pad.
pub const FLY: &[Binding<Action>] = &[
    hinted(
        &[Key::Char('F')],
        Action::Hover,
        "Hover, or let go of the controls as they are",
        "hover",
    ),
    key(&[Key::Char('8')], Action::Course((Way::Ahead, 1)), "Ahead: 0.5 m/s more"),
    key(&[Key::Char('2')], Action::Course((Way::Ahead, -1)), "Back: 0.5 m/s more"),
    key(&[Key::Char('4')], Action::Course((Way::Left, 1)), "To the left: 0.5 m/s more"),
    key(&[Key::Char('6')], Action::Course((Way::Left, -1)), "To the right: 0.5 m/s more"),
    key(&[Key::Char('u')], Action::Course((Way::Up, 1)), "Up: 0.5 m/s more"),
    key(&[Key::Char('d')], Action::Course((Way::Up, -1)), "Down: 0.5 m/s more"),
    key(&[Key::Char('7')], Action::Course((Way::Turn, 1)), "Turn to the left: 30 deg/s more"),
    key(&[Key::Char('9')], Action::Course((Way::Turn, -1)), "Turn to the right: 30 deg/s more"),
    hinted(&[Key::Char('5')], Action::Stop, "Stop, and hover there", "stop"),
];

/// The key of an action, for a text about it.
pub fn key_of(action: Action) -> String {
    let mut all = TABLES.iter().flat_map(|(_, table)| *table);
    let binding = all.find(|binding| binding.action == action);
    binding.and_then(|binding| binding.keys.first()).map_or(String::new(), ToString::to_string)
}

/// The time that is shown.
pub const TIME: &[Binding<Action>] = &[
    key(&[Key::Left], Action::Earlier, "Look at an earlier moment; the run goes on"),
    key(&[Key::Right], Action::Later, "Look at a later moment"),
    key(&[Key::Char(',')], Action::Back(1), "One moment back; . is one forward"),
    key(&[Key::Char('<')], Action::Back(100), "100 moments back; > is 100 forward"),
    key(&[Key::Home], Action::Start, "Look at the start"),
    key(&[Key::End], Action::Now, "Look at the present, or the end of a recording"),
];

/// The panels and their lists.
pub const PANELS: &[Binding<Action>] = &[
    hinted(&[Key::Tab], Action::NextPage, "Go to the next panel", "panels"),
    key(&[Key::BackTab], Action::LastPage, "Go to the panel before"),
    key(&[Key::Up], Action::Move(Move::Up), "Up in the list, or to the plot before"),
    key(&[Key::Down], Action::Move(Move::Down), "Down in the list, or to the next plot"),
    key(&[Key::PageUp], Action::Move(Move::PageUp), "Up by a page"),
    key(&[Key::PageDown], Action::Move(Move::PageDown), "Down by a page"),
    key(&[Key::Char('g')], Action::Move(Move::First), "To the first in the list"),
    key(&[Key::Char('G')], Action::Move(Move::Last), "To the last in the list"),
    hinted(&[Key::Enter], Action::Enter, "Open or close a part, or change a value", "open, change"),
    hinted(&[Key::Char('/')], Action::Search, "Search the values, or the parts there", "search"),
    hinted(&[Key::Char('p')], Action::Plot, "Plot the chosen value, or no longer", "plot"),
    key(&[Key::Char('t')], Action::Span, "How much time the plots show"),
    key(&[Key::Escape], Action::Leave, "Hide a message, or leave a search or a part"),
];

/// All of them, with what they are about.
pub const TABLES: [(&str, &[Binding<Action>]); 4] =
    [("Run", RUN), ("Fly", FLY), ("Time", TIME), ("Panels", PANELS)];
