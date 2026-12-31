//! Listens to gamepads.

use std::io;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::mpsc::{Receiver, Sender, channel};
use std::sync::{Arc, Mutex, PoisonError};
use std::thread::{Builder, JoinHandle};
use std::time::Duration;

use gilrs::{Axis, Button, EventType, GamepadId, Gilrs, GilrsBuilder};

use crate::Sticks;

/// What a button does.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum PadButton {
    /// Runs or pauses: the menu button on the right, "Start".
    Run,
    /// Goes back to the start: the menu button on the left, "Select" or "Back".
    Reset,
    /// Takes the next flight level: the upper one of the four, "Y" or a triangle.
    NextLevel,
}

/// The gamepad that was used last.
#[derive(Clone, Debug, PartialEq)]
pub struct Pad {
    /// Its name, for people.
    pub name: String,
    /// Its sticks.
    pub sticks: Sticks,
}

/// All gamepads of the machine. They have a thread of their own, because some systems tell
/// about them only to the thread that began to listen.
#[derive(Debug)]
pub struct Gamepads {
    pad: Arc<Mutex<Option<Pad>>>,
    buttons: Receiver<PadButton>,
    is_closed: Arc<AtomicBool>,
    thread: Option<JoinHandle<()>>,
}

/// How long it waits for news until it looks whether it should end.
const PATIENCE: Duration = Duration::from_millis(100);

impl Gamepads {
    /// Begins to listen. A gamepad can come and go at any time.
    ///
    /// # Errors
    ///
    /// If the system gives no thread. Where gamepads are not possible, there just never is one.
    pub fn listen() -> io::Result<Self> {
        let pad = Arc::<Mutex<Option<Pad>>>::default();
        let is_closed = Arc::<AtomicBool>::default();
        let (sender, buttons) = channel();
        let (theirs, stop) = (Arc::clone(&pad), Arc::clone(&is_closed));
        let thread = Builder::new().name("gamepads".into()).spawn(move || {
            // Its own dead zone is for each axis alone. Ours is round.
            let Ok(mut gilrs) = GilrsBuilder::new().with_default_filters(false).build() else {
                return;
            };
            let mut used = None;
            while !stop.load(Ordering::Relaxed) {
                let Some(event) = gilrs.next_event_blocking(Some(PATIENCE)) else { continue };
                if let EventType::ButtonPressed(button, _) = event.event
                    && let Some(button) = meaning(button)
                {
                    let _ = sender.send(button);
                }
                // One that is only plugged in does not take the place of another, and the end of
                // another changes nothing either.
                let is_other = used.is_some_and(|used| used != event.id);
                let changes_little =
                    matches!(event.event, EventType::Connected | EventType::Disconnected);
                if is_other && changes_little {
                    continue;
                }
                let now = look(&gilrs, event.id);
                used = now.is_some().then_some(event.id);
                *theirs.lock().unwrap_or_else(PoisonError::into_inner) = now;
            }
        })?;
        Ok(Self { pad, buttons, is_closed, thread: Some(thread) })
    }

    /// A gamepad that a program holds, so that tests can fly without hands.
    #[must_use]
    pub fn held_by_program() -> (Self, PadHolder) {
        let pad = Arc::<Mutex<Option<Pad>>>::default();
        let (sender, buttons) = channel();
        let holder = PadHolder { pad: Arc::clone(&pad), buttons: sender };
        (Self { pad, buttons, is_closed: Arc::default(), thread: None }, holder)
    }

    /// The gamepad as it is now. `None` if there is none, or it was taken away.
    #[must_use]
    pub fn pad(&self) -> Option<Pad> {
        self.pad.lock().unwrap_or_else(PoisonError::into_inner).clone()
    }

    /// The buttons that were pressed since the last time.
    pub fn buttons(&self) -> impl Iterator<Item = PadButton> {
        self.buttons.try_iter()
    }
}

impl Drop for Gamepads {
    fn drop(&mut self) {
        self.is_closed.store(true, Ordering::Relaxed);
        if let Some(thread) = self.thread.take() {
            let _ = thread.join();
        }
    }
}

/// The other end of [`Gamepads::held_by_program`].
#[derive(Debug)]
pub struct PadHolder {
    pad: Arc<Mutex<Option<Pad>>>,
    buttons: Sender<PadButton>,
}

impl PadHolder {
    /// Moves the left and the right stick, to the right and up, each from -1 to 1.
    pub fn move_sticks(&self, left: [f64; 2], right: [f64; 2]) {
        let pad = Pad { name: "A program".into(), sticks: Sticks::from_pad(left, right) };
        *self.pad.lock().unwrap_or_else(PoisonError::into_inner) = Some(pad);
    }

    /// Presses a button.
    pub fn press(&self, button: PadButton) {
        // Without anybody who listens, nothing happens.
        let _ = self.buttons.send(button);
    }
}

/// A gamepad as it is now, unless it is gone.
fn look(gilrs: &Gilrs, id: GamepadId) -> Option<Pad> {
    let gamepad = gilrs.connected_gamepad(id)?;
    let value = |axis| f64::from(gamepad.value(axis));
    let left = [value(Axis::LeftStickX), value(Axis::LeftStickY)];
    let right = [value(Axis::RightStickX), value(Axis::RightStickY)];
    Some(Pad { name: gamepad.name().to_owned(), sticks: Sticks::from_pad(left, right) })
}

fn meaning(button: Button) -> Option<PadButton> {
    match button {
        Button::Start => Some(PadButton::Run),
        Button::Select => Some(PadButton::Reset),
        Button::North => Some(PadButton::NextLevel),
        _ => None,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn it_begins_and_ends_without_a_gamepad() {
        let gamepads = Gamepads::listen().unwrap();
        // Whoever runs the tests may have one, so nothing is said about it.
        let _ = gamepads.pad();
        drop(gamepads);
    }

    #[test]
    fn only_three_buttons_do_something() {
        assert_eq!(meaning(Button::Start), Some(PadButton::Run));
        assert_eq!(meaning(Button::Select), Some(PadButton::Reset));
        assert_eq!(meaning(Button::North), Some(PadButton::NextLevel));
        assert_eq!(meaning(Button::South), None);
        assert_eq!(meaning(Button::Unknown), None);
    }
}
