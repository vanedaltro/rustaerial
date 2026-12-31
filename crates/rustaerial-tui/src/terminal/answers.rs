//! What the terminal itself says about how it shows images. Termite does not ask it.

/// The size of a character in pixels.
pub fn cell_pixels() -> [u16; 2] {
    // The same as Termite takes when the terminal does not say it.
    const USUAL: [u16; 2] = [termite::DEFAULT_CELL_PIXELS.0, termite::DEFAULT_CELL_PIXELS.1];
    #[cfg(unix)]
    if let Ok(size) = rustix::termios::tcgetwinsize(rustix::stdio::stdout())
        && let (Some(width), Some(height)) =
            (size.ws_xpixel.checked_div(size.ws_col), size.ws_ypixel.checked_div(size.ws_row))
        && width > 0
        && height > 0
    {
        return [width, height];
    }
    USUAL
}

/// Sends "Primary Device Attributes", which every terminal answers. An answer that comes too
/// late is no key, so it does no harm.
#[cfg(unix)]
pub fn knows_sixel() -> bool {
    use std::io::Write;
    use std::time::{Duration, Instant};

    use rustix::event::{PollFd, PollFlags, Timespec, poll};
    use rustix::termios::{LocalModes, tcgetattr};

    /// Longer nobody waits for a key either.
    const PATIENCE: Duration = Duration::from_millis(700);
    let stdin = rustix::stdio::stdin();
    // Only while the app has the terminal does the answer come here, and not on the screen.
    if tcgetattr(stdin).map_or(true, |modes| modes.local_modes.contains(LocalModes::ICANON)) {
        return false;
    }
    let mut stdout = std::io::stdout().lock();
    if stdout.write_all(b"\x1b[c").and_then(|()| stdout.flush()).is_err() {
        return false;
    }
    let started = Instant::now();
    let mut answer = Vec::new();
    while let Some(left) = PATIENCE.checked_sub(started.elapsed())
        && answer.len() < 4096
    {
        let left = Timespec { tv_sec: 0, tv_nsec: left.subsec_nanos().into() };
        let mut input = [PollFd::new(&stdin, PollFlags::IN)];
        let mut bytes = [0; 256];
        match poll(&mut input, Some(&left)) {
            Ok(1..) => match rustix::io::read(stdin, &mut bytes) {
                Ok(count @ 1..) => answer.extend(&bytes[..count]),
                _ => return false,
            },
            _ => return false,
        }
        if let Some(has_sixel) = read_attributes(&answer) {
            return has_sixel;
        }
    }
    false
}

/// The console of Windows gives answers only to those who read its input in another way.
#[cfg(not(unix))]
pub fn knows_sixel() -> bool {
    false
}

/// Whether number 4 is in an answer such as `ESC [ ? 62 ; 4 c`. `None` if it is not there yet.
#[cfg_attr(not(unix), allow(dead_code, reason = "only Unix asks"))]
fn read_attributes(answer: &[u8]) -> Option<bool> {
    let start = answer.windows(3).position(|bytes| bytes == b"\x1b[?")? + 3;
    let end = start + answer[start..].iter().position(|byte| *byte == b'c')?;
    Some(answer[start..end].split(|byte| *byte == b';').skip(1).any(|number| number == b"4"))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn answers_about_sixel_are_read() {
        assert_eq!(read_attributes(b"\x1b[?62;4;22c"), Some(true));
        assert_eq!(read_attributes(b"abc\x1b[?64;1;14;22c"), Some(false));
        assert_eq!(read_attributes(b"\x1b[?4c"), Some(false));
        for part in [&b""[..], b"\x1b[?62;4", b"\x1b[A", b"c"] {
            assert_eq!(read_attributes(part), None);
        }
    }
}
