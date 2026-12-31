//! A terminal for tests. What a program writes into it goes through an emulator that others
//! wrote, so a test sees what a person would see. The tests of `rustaerial-cli` have this file
//! as well.

use std::io::{Read, Write};
use std::sync::atomic::{AtomicBool, Ordering::SeqCst};
use std::sync::{Arc, Mutex, MutexGuard};
use std::thread;
use std::time::{Duration, Instant};

use portable_pty::{Child, CommandBuilder, MasterPty, PtySize, SlavePty, native_pty_system};
use vt100::{MouseProtocolMode, Parser};

/// Long enough for a busy machine.
const PATIENCE: Duration = Duration::from_secs(30);

/// What came out of the terminal.
struct Seen {
    parser: Parser,
    /// All of it.
    bytes: Vec<u8>,
}

type Writer = Arc<Mutex<Box<dyn Write + Send>>>;

/// A terminal with a program in it.
pub struct Pty {
    child: Box<dyn Child + Send + Sync>,
    writer: Writer,
    seen: Arc<Mutex<Seen>>,
    is_reading: Arc<AtomicBool>,
    is_gone: Arc<AtomicBool>,
    /// Its settings before the program began, as text.
    #[cfg(unix)]
    before: String,
    master: Option<Box<dyn MasterPty + Send>>,
    /// Kept open, so that its settings can be read when the program is gone.
    slave: Option<Box<dyn SlavePty + Send>>,
}

fn pty_size([columns, rows]: [u16; 2]) -> PtySize {
    PtySize { cols: columns, rows, ..PtySize::default() }
}

impl Pty {
    /// Starts a program in a terminal that knows all colours and shows no images, unless the
    /// command says something else. The terminal in which somebody runs the tests may be another
    /// one.
    pub fn start(mut command: CommandBuilder, size: [u16; 2]) -> Self {
        for (name, value) in [
            ("TERM", "xterm-256color"),
            ("COLORTERM", "truecolor"),
            ("NO_COLOR", ""),
            ("TERMITE_IMAGE_PROTOCOL", "cells"),
        ] {
            if !command.iter_extra_env_as_str().any(|(other, _)| other == name) {
                command.env(name, value);
            }
        }
        let pair = native_pty_system().openpty(pty_size(size)).unwrap();
        #[cfg(unix)]
        let before = format!("{:?}", pair.master.get_termios());
        let mut reader = pair.master.try_clone_reader().unwrap();
        let writer: Writer = Arc::new(Mutex::new(pair.master.take_writer().unwrap()));
        let parser = Parser::new(size[1], size[0], 0);
        let seen = Arc::new(Mutex::new(Seen { parser, bytes: Vec::new() }));
        let is_reading = Arc::new(AtomicBool::new(true));
        let is_gone = Arc::new(AtomicBool::new(false));
        let child = pair.slave.spawn_command(command).unwrap();

        let (theirs, answers) = (Arc::clone(&seen), Arc::clone(&writer));
        let (reads, gone) = (Arc::clone(&is_reading), Arc::clone(&is_gone));
        thread::spawn(move || {
            let mut buffer = [0; 4096];
            loop {
                while !reads.load(SeqCst) {
                    thread::sleep(Duration::from_millis(5));
                }
                let Ok(count @ 1..) = reader.read(&mut buffer) else { return };
                if gone.load(SeqCst) {
                    // Windows waits until somebody has read everything, and takes the
                    // terminal away by itself.
                    if cfg!(windows) {
                        continue;
                    }
                    return;
                }
                let mut seen = theirs.lock().unwrap();
                seen.bytes.extend(&buffer[..count]);
                seen.parser.process(&buffer[..count]);
                drop(seen);
                // The console of Windows asks where the cursor is before it does anything.
                if buffer[..count].windows(4).any(|bytes| bytes == b"\x1b[6n") {
                    let _ = answers.lock().unwrap().write_all(b"\x1b[1;1R");
                }
            }
        });
        Self {
            child,
            writer,
            seen,
            is_reading,
            is_gone,
            #[cfg(unix)]
            before,
            master: Some(pair.master),
            slave: Some(pair.slave),
        }
    }

    fn seen(&self) -> MutexGuard<'_, Seen> {
        self.seen.lock().unwrap()
    }

    /// Types something. `\x1b[A` is the arrow up, and `\x03` is Ctrl+C.
    pub fn send(&self, keys: &str) {
        let mut writer = self.writer.lock().unwrap();
        writer.write_all(keys.as_bytes()).unwrap();
        writer.flush().unwrap();
    }

    /// The characters that are in the terminal now. A long line that the terminal wrapped is one
    /// line here. See [`rows`](Self::rows) for where something is.
    pub fn text(&self) -> String {
        self.seen().parser.screen().contents()
    }

    /// The same row by row, as a person sees them.
    ///
    /// The console of Windows draws a picture by itself. It writes a row that is full and the
    /// next one without moving the cursor between them, so the emulator takes both for one line
    /// that was wrapped, and [`text`](Self::text) has them as one.
    pub fn rows(&self) -> Vec<String> {
        let seen = self.seen();
        let screen = seen.parser.screen();
        screen.rows(0, screen.size().1).collect()
    }

    /// Everything that the program sent.
    pub fn bytes(&self) -> Vec<u8> {
        self.seen().bytes.clone()
    }

    /// Waits until something can be read in the terminal.
    #[track_caller]
    pub fn wait_for(&self, text: &str) {
        self.wait(text, |pty| pty.text().contains(text));
    }

    #[track_caller]
    pub fn wait(&self, what: &str, is_so: impl Fn(&Self) -> bool) {
        let started = Instant::now();
        while !is_so(self) {
            assert!(started.elapsed() < PATIENCE, "no {what} in:\n{}", self.text());
            thread::sleep(Duration::from_millis(10));
        }
    }

    pub fn resize(&self, size: [u16; 2]) {
        self.seen().parser.screen_mut().set_size(size[1], size[0]);
        self.master.as_ref().unwrap().resize(pty_size(size)).unwrap();
    }

    /// Stops or goes on to read what the program sends, like a connection that hangs.
    pub fn read(&self, is_reading: bool) {
        self.is_reading.store(is_reading, SeqCst);
    }

    /// Takes the terminal away from the program, like a window that is closed. The program
    /// has to send something once more, because only then the last user of the terminal ends.
    pub fn hang_up(&mut self) {
        self.is_gone.store(true, SeqCst);
        self.slave = None;
        self.master = None;
        *self.writer.lock().unwrap() = Box::new(std::io::sink());
    }

    #[cfg(unix)]
    pub fn signal(&self, name: &str) {
        let id = self.child.process_id().unwrap().to_string();
        let status = std::process::Command::new("kill").args(["-s", name, &id]).status();
        assert!(status.unwrap().success());
    }

    /// Waits for the program to end. Returns its exit code, or the name of the signal.
    #[track_caller]
    pub fn end(&mut self) -> Result<u32, String> {
        let started = Instant::now();
        loop {
            if let Some(status) = self.child.try_wait().unwrap() {
                return status.signal().map_or(Ok(status.exit_code()), |name| Err(name.into()));
            }
            assert!(started.elapsed() < PATIENCE, "it goes on:\n{}", self.text());
            thread::sleep(Duration::from_millis(10));
        }
    }

    /// Whether the terminal is as a shell needs it: what was in it before, with a cursor, and
    /// what is typed is only text.
    pub fn is_restored(&self) -> bool {
        #[cfg(unix)]
        {
            let settings = self.master.as_ref().unwrap().get_termios();
            if format!("{settings:?}") != self.before {
                return false;
            }
        }
        let seen = self.seen();
        let screen = seen.parser.screen();
        !screen.alternate_screen()
            && !screen.hide_cursor()
            && !screen.bracketed_paste()
            && screen.mouse_protocol_mode() == MouseProtocolMode::None
    }
}

impl Drop for Pty {
    fn drop(&mut self) {
        // After a test that failed, the program may still run.
        let _ = self.child.kill();
    }
}
