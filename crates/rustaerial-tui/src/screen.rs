//! What the app can show.

use std::sync::{Arc, OnceLock};
use std::time::Duration;

use termite::{Node, PointerKind, Size, Waker};

use crate::TuiError;
use crate::keys::{Key, Section};
use crate::theme::Theme;

/// The smallest terminal in which a screen has to be useful.
pub const SMALLEST: Size = Size::new(80, 24);

/// Something that fills the terminal. It has plain data and knows no terminal.
pub trait Screen {
    /// Takes over what happened since the last picture, this long ago.
    fn update(&mut self, elapsed: Duration);

    /// Whether the next picture will be another one although nobody does anything. If not, it
    /// is drawn again after a key, and when the [`Bell`] rings.
    fn is_moving(&self) -> bool;

    /// A key was pressed. Returns whether it means something here. If not, it can be one of
    /// [`COMMON`](crate::shell::COMMON). A screen in which text is typed takes all of them.
    fn press(&mut self, key: Key) -> bool;

    /// Text was pasted. It is not typed key by key, so a letter in it is no command.
    fn paste(&mut self, _text: &str) {}

    /// Something was done with the mouse at this column and row. Whatever it does, a key does
    /// too.
    fn point(&mut self, _at: [u16; 2], _pointer: PointerKind) {}

    /// Everything as characters, of just this size, which is at least [`SMALLEST`].
    fn node(&mut self, size: Size, theme: &Theme) -> Node;

    /// The keys for the page of help, in parts with a title.
    fn help(&self) -> Vec<Section>;

    /// Ends it, when the terminal is as before.
    ///
    /// # Errors
    ///
    /// What the user should still read then: that the simulation failed, or that something
    /// could not be finished.
    fn close(self: Box<Self>) -> Result<(), TuiError>;
}

/// Lets other threads say that there is something new to show.
#[derive(Clone, Debug, Default)]
pub struct Bell(Arc<OnceLock<Waker>>);

impl Bell {
    /// Has the terminal drawn soon. Before it is there, and after it is gone, nothing happens.
    pub fn ring(&self) {
        if let Some(waker) = self.0.get() {
            waker.wake();
        }
    }

    pub(crate) fn hang(&self, waker: Waker) {
        // There is only one terminal.
        let _ = self.0.set(waker);
    }
}
