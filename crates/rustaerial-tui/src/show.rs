//! The loop: takes keys, and draws when there is something new.

use std::io::{Write, stderr};
use std::time::{Duration, Instant};

use termite::{InteractionInput, PointerKind};

use crate::TuiError;
use crate::keys::Key;
use crate::screen::Bell;
use crate::shell::{Next, Shell};
use crate::terminal::{Panics, Terminal, Watch};

/// The least time between two pictures: 30 in a second.
const PERIOD: Duration = Duration::from_nanos(1_000_000_000 / 30);
/// How often it looks around when nothing happens.
const IDLE: Duration = Duration::from_millis(250);

/// Shows it until somebody ends it. The terminal is then as before.
pub fn show(shell: Shell, bell: &Bell) -> Result<(), TuiError> {
    let panics = Panics::catch();
    let watch = Watch::start(bell)?;
    let mut shell = shell;
    // The terminal lives only in here.
    let ended = panics.guard(|| go(&mut shell, &watch, &panics, bell));
    watch.has_ended();
    // This can take a while, for example to finish a recording.
    let closed = panics.guard(|| shell.close());
    match (ended, closed) {
        (Ok(()), closed) => closed,
        (Err(error), Ok(())) => Err(error),
        (Err(error), Err(other)) => {
            if error != other {
                let _ = writeln!(stderr(), "error: {other}");
            }
            Err(error)
        }
    }
}

fn go(shell: &mut Shell, watch: &Watch, panics: &Panics, bell: &Bell) -> Result<(), TuiError> {
    let mut terminal = Terminal::open(&shell.theme, bell)?;
    let mut last = Instant::now();
    loop {
        let started = Instant::now();
        shell.update(started - last);
        last = started;
        terminal.draw(|size| shell.node(size))?;
        // Over a slow connection, drawing waits for the text to get through. Then there are
        // fewer pictures, so that half of the time is left for the keys.
        let next = started + PERIOD.max(2 * started.elapsed());

        let mut is_new = shell.is_moving();
        loop {
            // Another thread may have ended, and nothing would move any more.
            if let Some(error) = panics.first().or_else(|| watch.end()) {
                return Err(error);
            }
            let now = Instant::now();
            if is_new && now >= next {
                break;
            }
            let wait = if is_new { next - now } else { IDLE };
            let input = terminal.input(wait)?;
            let asked = match &input {
                Some(InteractionInput::Paste { text }) => {
                    shell.paste(text);
                    Next::GoOn
                }
                // That it only moves is of no interest, and no reason to draw.
                Some(InteractionInput::Pointer { pointer: PointerKind::Move, .. }) => continue,
                Some(InteractionInput::Pointer { column, row, pointer, .. }) => {
                    shell.point([*column, *row], *pointer);
                    Next::GoOn
                }
                Some(input) => Key::from_input(input).map_or(Next::GoOn, |key| shell.press(key)),
                None if watch.should_stop() => Next::Suspend,
                None => Next::GoOn,
            };
            // Without an input, somebody rang if the time is not over.
            is_new |= input.is_some() || now.elapsed() < wait;
            match asked {
                Next::GoOn => {}
                Next::Quit => return Ok(()),
                Next::Redraw => terminal.lend(|| {})?,
                Next::Suspend => {
                    terminal.lend(Watch::stop)?;
                    // What happened meanwhile was not seen, so a recording does not jump.
                    last = Instant::now();
                }
            }
        }
        terminal.set_theme(&shell.theme)?;
    }
}

#[cfg(test)]
mod tests {
    use std::thread;

    use portable_pty::CommandBuilder;
    use termite::{Node, Size};

    use super::*;
    use crate::keys::Section;
    use crate::paper::Paper;
    use crate::screen::Screen;
    use crate::testing::{pty::Pty, theme};
    use crate::theme::{Ink, Theme};

    /// Says to a test program what it shall do instead of testing.
    const PART: &str = "RUSTAERIAL_TUI_TEST";

    /// Fills the terminal with other letters each time, and says which picture it is. The key p
    /// breaks it, and t breaks another thread.
    struct Wild(u32);

    impl Screen for Wild {
        fn update(&mut self, _: Duration) {
            self.0 += 1;
        }

        fn is_moving(&self) -> bool {
            true
        }

        fn press(&mut self, key: Key) -> bool {
            match key {
                Key::Char('p') => panic!("a mistake here"),
                Key::Char('t') => drop(thread::spawn(|| panic!("a mistake there"))),
                _ => return false,
            }
            true
        }

        fn node(&mut self, size: Size, theme: &Theme) -> Node {
            let mut paper = Paper::new(size, theme);
            let number = self.0 as usize % 26;
            let line = char::from(b"ABCDEFGHIJKLMNOPQRSTUVWXYZ"[number]).to_string();
            let line = line.repeat(size.columns.into());
            for row in 0..size.rows {
                paper.text(0, row, Ink::Curve(number), &line);
            }
            paper.text(0, 0, Ink::Text, &format!("Picture {} ", self.0));
            paper.node(0)
        }

        fn help(&self) -> Vec<Section> {
            Vec::new()
        }

        fn close(self: Box<Self>) -> Result<(), TuiError> {
            Err(TuiError::Unfinished("closed properly".into()))
        }
    }

    /// Runs only this test, in a terminal, as the program that shows [`Wild`].
    fn wild() -> Pty {
        let mut command = CommandBuilder::new(std::env::current_exe().unwrap());
        command.args(["--exact", "show::tests::a_program_for_the_others", "--nocapture"]);
        command.env(PART, "wild");
        let pty = Pty::start(command, [80, 24]);
        pty.wait_for("Picture ");
        pty
    }

    #[test]
    fn a_program_for_the_others() {
        if std::env::var_os(PART).is_some() {
            let result = show(Shell::new(Box::new(Wild(0)), theme()), &Bell::default());
            println!("It ended with: {}.", result.unwrap_err());
        }
    }

    #[test]
    fn the_end_gives_the_terminal_back() {
        let mut pty = wild();
        assert!(!pty.is_restored());
        pty.send("q");
        assert_eq!(pty.end(), Ok(0));
        pty.wait_for("It ended with: closed properly.");
        assert!(pty.is_restored());
    }

    #[test]
    fn a_panic_gives_the_terminal_back_and_can_be_read() {
        for (key, said) in [("p", "a mistake here"), ("t", "a mistake there")] {
            let mut pty = wild();
            pty.send(key);
            assert_eq!(pty.end(), Ok(0));
            pty.wait_for(said);
            pty.wait_for("closed properly");
            assert!(pty.text().contains("a mistake in rustaerial"), "{}", pty.text());
            assert!(pty.is_restored());
        }
    }

    /// The pictures are counted by the program itself. What arrives here cannot be counted: the
    /// console of Windows draws them again in its own way, with other bytes and at other times.
    #[test]
    fn pictures_come_at_most_30_times_in_a_second() {
        let pty = wild();
        let read = |pty: &Pty| {
            let text = pty.text();
            let (_, number) = text.split_once("Picture ").unwrap();
            number.split(' ').next().unwrap().parse::<u32>().ok()
        };
        // Some of its digits can still be those of the picture before, but not for long.
        let count = |pty: &Pty| loop {
            let first = read(pty);
            thread::sleep(Duration::from_millis(3));
            if let Some(number) = first.filter(|_| first == read(pty)) {
                return number;
            }
        };
        let (before, started) = (count(&pty), Instant::now());
        thread::sleep(Duration::from_secs(1));
        let pictures = count(&pty) - before;
        let most = started.elapsed().as_secs_f64() * 30.0 + 2.0;
        assert!(pictures > 3 && f64::from(pictures) < most, "{pictures} pictures, {most}");
    }

    /// The program then waits in the middle of writing.
    #[cfg(unix)]
    #[test]
    fn a_terminal_that_takes_no_text_cannot_hold_it_up() {
        let mut pty = wild();
        pty.read(false);
        thread::sleep(Duration::from_millis(500));
        pty.signal("TERM");
        // By then it is ended from outside, or it would end by itself with another result.
        // macOS keeps the first program of a terminal until its text is read.
        thread::sleep(Duration::from_secs(5));
        pty.read(true);
        assert!(pty.end().unwrap_err().contains("Terminated"));
    }
}
