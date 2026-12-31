//! Takes the terminal and gives it back, whatever happens.
//!
//! Termite gives it back when the session is dropped, also while a panic goes through. This
//! module adds what it leaves to its programs: what a panic says must wait until there is a
//! terminal to read it in, signals must not end the program before that, and a terminal can
//! go away.

pub mod answers;

use std::panic::{self, AssertUnwindSafe, PanicHookInfo};
use std::sync::{Arc, Mutex, PoisonError};
use std::time::Duration;

use termite::{Error, InteractionInput, Node, Session, SessionOptions, Size};

use crate::TuiError;
use crate::screen::Bell;
use crate::theme::Theme;

/// Finds out early whether there is a terminal that can show the app.
pub fn check() -> Result<(), TuiError> {
    use std::io::{IsTerminal, stdin, stdout};
    if !stdin().is_terminal() || !stdout().is_terminal() {
        return Err(TuiError::Terminal(
            "this needs a terminal for its input and output. Without one, use `rustaerial run`"
                .into(),
        ));
    }
    if std::env::var("TERM").is_ok_and(|name| name == "dumb") {
        return Err(TuiError::Terminal(
            "this terminal says that it can only show lines (TERM=dumb). Use another one, or \
             `rustaerial run`"
                .into(),
        ));
    }
    Ok(())
}

/// The terminal while the app has it. It is as before when this is dropped.
pub struct Terminal {
    session: Session,
    /// The size that Termite draws for. It hears of a new one only as an input.
    size: Size,
    #[cfg(unix)]
    reader: unix::Reader,
}

impl Terminal {
    pub fn open(theme: &Theme, bell: &Bell) -> Result<Self, TuiError> {
        let mut options = SessionOptions::new();
        options.input = options.input.with_paste(true).with_mouse(true);
        let base = theme.base();
        let mut session =
            Session::open(options, termite::Theme::new(base, base, base, base)).map_err(broken)?;
        bell.hang(session.waker());
        theme.apply(&mut session).map_err(broken)?;
        Ok(Self {
            size: size(&session)?,
            session,
            #[cfg(unix)]
            reader: unix::Reader::new(),
        })
    }

    pub fn set_theme(&mut self, theme: &Theme) -> Result<(), TuiError> {
        theme.apply(&mut self.session).map_err(broken)
    }

    /// Shows a picture of just the size of the terminal. Only what changed is sent.
    pub fn draw(&mut self, node: impl FnOnce(Size) -> Node) -> Result<(), TuiError> {
        self.session.submit(node(self.size)).map_err(broken)?;
        self.session.draw().map(drop).map_err(broken)
    }

    /// Waits for an input, but no longer than this, and not when the [`Bell`] rings.
    pub fn input(&mut self, wait: Duration) -> Result<Option<InteractionInput>, TuiError> {
        #[cfg(unix)]
        self.reader.remind(self.size);
        let input = self.session.poll_interaction(wait).map_err(broken)?.map(|routed| routed.input);
        if let Some(InteractionInput::Resize { columns, rows }) = input {
            self.size = Size::new(columns, rows);
        }
        Ok(input)
    }

    /// Gives the terminal back while this runs. After that everything is sent again.
    pub fn lend(&mut self, run: impl FnOnce()) -> Result<(), TuiError> {
        self.session.with_suspended_terminal(run).map_err(broken)?;
        self.size = size(&self.session)?;
        Ok(())
    }
}

/// The size of the terminal when the session took it.
fn size(session: &Session) -> Result<Size, TuiError> {
    let area = session.transport_capabilities().map_err(broken)?.area;
    Ok(Size::new(area.width, area.height))
}

fn broken(error: Error) -> TuiError {
    TuiError::Terminal(match error {
        Error::Io(error) => format!("the terminal cannot be used: {error}"),
        error => format!("the terminal cannot be used: {error}"),
    })
}

type Hook = Box<dyn Fn(&PanicHookInfo<'_>) + Send + Sync>;

/// Keeps what panics say, in any thread, instead of having it written over the picture.
pub struct Panics {
    said: Arc<Mutex<Vec<String>>>,
    usual: Option<Hook>,
}

impl Panics {
    pub fn catch() -> Self {
        let said = Arc::<Mutex<Vec<String>>>::default();
        let theirs = Arc::clone(&said);
        let usual = panic::take_hook();
        panic::set_hook(Box::new(move |panic| {
            theirs.lock().unwrap_or_else(PoisonError::into_inner).push(panic.to_string());
        }));
        Self { said, usual: Some(usual) }
    }

    /// The first one, which is often the cause of the others.
    pub fn first(&self) -> Option<TuiError> {
        let said = self.said.lock().unwrap_or_else(PoisonError::into_inner);
        said.first().map(|text| TuiError::Broken(text.clone()))
    }

    /// Does something, and turns a panic into an error.
    pub fn guard<T>(&self, run: impl FnOnce() -> Result<T, TuiError>) -> Result<T, TuiError> {
        // Nothing that it had is used again.
        panic::catch_unwind(AssertUnwindSafe(run))
            .unwrap_or_else(|_| Err(self.first().unwrap_or(TuiError::Broken(String::new()))))
    }
}

impl Drop for Panics {
    fn drop(&mut self) {
        // While a panic goes on, the hook cannot be changed.
        if let Some(usual) = self.usual.take()
            && !std::thread::panicking()
        {
            panic::set_hook(usual);
        }
    }
}

#[cfg(not(unix))]
pub use elsewhere::Watch;
#[cfg(unix)]
pub use unix::Watch;

/// Windows ends a program together with its terminal, and Ctrl+C is a key.
#[cfg(not(unix))]
mod elsewhere {
    use super::{Bell, TuiError};

    pub struct Watch;

    #[allow(clippy::unnecessary_wraps, clippy::unused_self, reason = "others need it")]
    impl Watch {
        pub fn start(_: &Bell) -> Result<Self, TuiError> {
            Ok(Self)
        }

        pub fn end(&self) -> Option<TuiError> {
            None
        }

        pub fn should_stop(&self) -> bool {
            false
        }

        pub fn stop() {}

        pub fn has_ended(&self) {}
    }
}

#[cfg(unix)]
mod unix {
    use std::fs::File;
    use std::io;
    use std::sync::atomic::{AtomicBool, AtomicI32, Ordering::SeqCst};
    use std::sync::{Arc, OnceLock};
    use std::thread;
    use std::time::{Duration, Instant};

    use rustix::event::{PollFd, PollFlags, Timespec, poll};
    use rustix::pipe::pipe;
    use rustix::termios::{
        LocalModes, OptionalActions, SpecialCodeIndex, Termios, tcgetattr, tcgetwinsize, tcsetattr,
    };
    use signal_hook::consts::{SIGHUP, SIGINT, SIGQUIT, SIGTERM, SIGTSTP, SIGWINCH};
    use signal_hook::iterator::Signals;
    use signal_hook::low_level::{emulate_default_handler, raise};

    use super::{Bell, Size, TuiError};

    /// Between two looks at the signals and at whether the terminal is there.
    const PAUSE: Duration = Duration::from_millis(100);
    /// How long the app may take to give the terminal back after a signal.
    const PATIENCE: Duration = Duration::from_secs(3);

    /// Looks for signals, and whether the terminal is still there, on a thread of its own.
    pub struct Watch(Arc<Seen>);

    #[derive(Default)]
    struct Seen {
        /// The signal that asks the app to end, or 0.
        signal: AtomicI32,
        /// Somebody wants the shell back for a while.
        stop: AtomicBool,
        /// The terminal is gone, for example with its connection.
        is_gone: AtomicBool,
        /// The app does not have the terminal any more.
        has_ended: AtomicBool,
        /// Nobody watches any more.
        is_over: AtomicBool,
    }

    impl Watch {
        /// Begins before the app takes the terminal, so that no signal comes in between.
        pub fn start(bell: &Bell) -> Result<Self, TuiError> {
            let failed = |error: io::Error| {
                TuiError::Terminal(format!("the system lets nobody listen to signals: {error}"))
            };
            let signals = Signals::new([SIGHUP, SIGINT, SIGQUIT, SIGTERM, SIGTSTP]);
            let mut signals = signals.map_err(failed)?;
            let before = tcgetattr(rustix::stdio::stdin()).ok();
            let seen = Arc::<Seen>::default();
            let (theirs, bell) = (Arc::clone(&seen), bell.clone());
            let watch = move || {
                let mut asked: Option<Instant> = None;
                while !theirs.is_over.load(SeqCst) {
                    for signal in signals.pending() {
                        if signal == SIGTSTP {
                            theirs.stop.store(true, SeqCst);
                        } else if asked.is_some() {
                            // Whoever asks twice does not want to wait.
                            force_end(signal, before.as_ref());
                        } else {
                            asked = Some(Instant::now());
                            theirs.signal.store(signal, SeqCst);
                        }
                        bell.ring();
                    }
                    if !theirs.is_gone.load(SeqCst) && is_gone() {
                        // Termite's input then reads the end of a file for ever, and nothing
                        // gets it out of there. An input that is only empty does.
                        keep_empty();
                        theirs.is_gone.store(true, SeqCst);
                        bell.ring();
                    }
                    // A terminal that takes no more text holds up the app in the middle of
                    // writing, where it cannot see that it should end.
                    if asked.is_some_and(|asked| asked.elapsed() > PATIENCE)
                        && !theirs.has_ended.load(SeqCst)
                    {
                        force_end(theirs.signal.load(SeqCst), before.as_ref());
                    }
                    thread::sleep(PAUSE);
                }
            };
            thread::Builder::new().name("terminal".into()).spawn(watch).map_err(failed)?;
            Ok(Self(seen))
        }

        /// Why the app has to end now, if it has to.
        pub fn end(&self) -> Option<TuiError> {
            match self.0.signal.load(SeqCst) {
                0 => {}
                signal => return Some(TuiError::Signal(signal)),
            }
            let is_gone = self.0.is_gone.load(SeqCst);
            is_gone.then(|| TuiError::Terminal("the terminal went away".into()))
        }

        /// Whether a signal asked to give the terminal back for a while. Tells it once.
        pub fn should_stop(&self) -> bool {
            self.0.stop.swap(false, SeqCst)
        }

        /// Stops this process until somebody lets it go on.
        pub fn stop() {
            let _ = emulate_default_handler(SIGTSTP);
        }

        /// The terminal is as before, so there is no hurry any more.
        pub fn has_ended(&self) {
            self.0.has_ended.store(true, SeqCst);
        }
    }

    impl Drop for Watch {
        fn drop(&mut self) {
            self.0.is_over.store(true, SeqCst);
        }
    }

    /// Ends the process while the app cannot. The terminal takes no text now, so it gets back
    /// only its settings.
    fn force_end(signal: i32, before: Option<&Termios>) {
        if let Some(before) = before {
            let _ = tcsetattr(rustix::stdio::stdin(), OptionalActions::Now, before);
        }
        let _ = emulate_default_handler(signal);
    }

    fn is_gone() -> bool {
        // macOS tells about it only those who also ask for input.
        state_of_input().intersects(PollFlags::HUP | PollFlags::ERR | PollFlags::NVAL)
    }

    /// Whether there is something to read, and whether there ever will be.
    fn state_of_input() -> PollFlags {
        let stdin = rustix::stdio::stdin();
        let mut input = [PollFd::new(&stdin, PollFlags::IN)];
        let at_once = Timespec { tv_sec: 0, tv_nsec: 0 };
        let polled = poll(&mut input, Some(&at_once));
        if polled.is_ok() { input[0].revents() } else { PollFlags::empty() }
    }

    /// Looks after what reads the input for Termite, crossterm 0.29. The system tells it once
    /// that there is a key, and once that there is a new size. If both come at the same moment,
    /// it takes one and forgets the other until the next of its kind.
    pub struct Reader {
        /// Where Termite asks for the size.
        terminal: Option<File>,
    }

    impl Reader {
        pub fn new() -> Self {
            Self { terminal: File::open("/dev/tty").ok() }
        }

        /// Has the system tell again what was forgotten. `known` is the size that Termite knows.
        pub fn remind(&self, known: Size) {
            let size = match &self.terminal {
                Some(terminal) => tcgetwinsize(terminal),
                None => tcgetwinsize(rustix::stdio::stdout()),
            };
            if let Ok(size) = size
                && (size.ws_col, size.ws_row) != (known.columns, known.rows)
                && size.ws_col > 0
                && size.ws_row > 0
            {
                let _ = raise(SIGWINCH);
            }
            if state_of_input() == PollFlags::IN {
                tell_of_input();
            }
        }
    }

    /// Makes the system tell everybody who waits for input that there is some. It does so when
    /// the terminal begins to collect lines. What was typed stays there.
    fn tell_of_input() {
        /// What stands for no key, `_POSIX_VDISABLE`.
        const DISABLED: u8 = if cfg!(target_os = "linux") { 0 } else { 0xff };
        let stdin = rustix::stdio::stdin();
        let Ok(before) = tcgetattr(stdin) else { return };
        if before.local_modes.contains(LocalModes::ICANON) {
            return;
        }
        let mut lines = before.clone();
        lines.local_modes.insert(LocalModes::ICANON);
        // For this moment, no key may delete what was typed before it, or end the input.
        for code in [SpecialCodeIndex::VEOF, SpecialCodeIndex::VERASE, SpecialCodeIndex::VKILL] {
            lines.special_codes[code] = DISABLED;
        }
        let _ = tcsetattr(stdin, OptionalActions::Now, &lines);
        let _ = tcsetattr(stdin, OptionalActions::Now, &before);
    }

    fn keep_empty() {
        /// The other end of the input. If it were closed, the input would end again.
        static OTHER: OnceLock<rustix::fd::OwnedFd> = OnceLock::new();
        if let Ok((input, other)) = pipe()
            && rustix::io::ioctl_fionbio(&input, true).is_ok()
            && rustix::stdio::dup2_stdin(&input).is_ok()
        {
            let _ = OTHER.set(other);
        }
    }
}
