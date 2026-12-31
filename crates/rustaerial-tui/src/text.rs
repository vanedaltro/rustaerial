//! Texts and numbers for people. Texts have to fit: names can be long, and letters can be two
//! columns wide.

use crate::paper::{fixed, width};

const DOTS: &str = "\u{2026}";

/// The beginning of a text, in at most so many columns.
pub fn fit(text: &str, room: u16) -> String {
    if fits(text, room) {
        return text.to_owned();
    }
    let mut used = 0;
    let mut end = 0;
    for (at, letter) in text.char_indices() {
        used += letter_width(letter);
        // One column is for the dots.
        if used >= room {
            break;
        }
        end = at + letter.len_utf8();
    }
    if room == 0 { String::new() } else { format!("{}{DOTS}", &text[..end]) }
}

/// The end of a text, in at most so many columns. The end of a path says more than its
/// beginning.
pub fn fit_end(text: &str, room: u16) -> String {
    if fits(text, room) {
        return text.to_owned();
    }
    let mut used = 0;
    let mut start = text.len();
    for (at, letter) in text.char_indices().rev() {
        used += letter_width(letter);
        if used >= room {
            break;
        }
        // An accent does not begin a text, because it would change the dots.
        if letter_width(letter) > 0 {
            start = at;
        }
    }
    if room == 0 { String::new() } else { format!("{DOTS}{}", &text[start..]) }
}

fn fits(text: &str, room: u16) -> bool {
    // Every letter has four bytes at most. So a very long text is not measured each time,
    // unless it is made of accents, which are shortened as well.
    text.len() <= 16 * usize::from(room) && width(text) <= room
}

/// How many columns a letter needs. A control character is shown as a question mark.
pub fn letter_width(letter: char) -> u16 {
    if letter.is_control() { 1 } else { width(letter.encode_utf8(&mut [0; 4])) }
}

/// A text in lines of at most so many columns, broken between words where that is possible.
/// If there are more than `most` lines, the last one ends with dots.
pub fn wrap(text: &str, room: u16, most: usize) -> Vec<String> {
    let mut lines: Vec<String> = Vec::new();
    let mut is_cut = false;
    'all: for paragraph in text.lines() {
        let mut line = String::new();
        for word in paragraph.split_whitespace() {
            let gap = u16::from(!line.is_empty());
            if fits(word, room.saturating_sub(width(&line) + gap)) {
                if gap > 0 {
                    line.push(' ');
                }
                line.push_str(word);
                continue;
            }
            if !line.is_empty() {
                lines.push(std::mem::take(&mut line));
            }
            if lines.len() >= most {
                is_cut = true;
                break 'all;
            }
            line = fit(word, room);
        }
        if lines.len() >= most {
            is_cut = true;
            break;
        }
        lines.push(line);
    }
    if is_cut && let Some(last) = lines.last_mut() {
        *last = fit(&format!("{last} {DOTS}"), room);
    }
    lines
}

/// A whole number with a space between thousands, or in millions.
pub fn count(number: u64) -> String {
    if number >= 100_000_000 {
        #[allow(clippy::cast_precision_loss, reason = "only a few digits are shown")]
        return format!("{} M", fixed(number as f64 / 1e6, 1));
    }
    let digits = number.to_string();
    let mut text = String::new();
    for (place, digit) in digits.chars().enumerate() {
        if place > 0 && (digits.len() - place).is_multiple_of(3) {
            text.push(' ');
        }
        text.push(digit);
    }
    text
}

/// A number, or a dash if there is none.
pub fn fixed_or_dash(number: Option<f64>, digits: usize) -> String {
    number.map_or("-".into(), |number| fixed(number, digits))
}

/// A number without digits behind the point, with spaces like those of [`count`].
pub fn whole(number: Option<f64>) -> String {
    #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss, reason = "it saturates")]
    number.map_or("-".into(), |number| count(number.round() as u64))
}

/// Seconds as hours, minutes and seconds.
pub fn duration(seconds: f64) -> String {
    #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss, reason = "it saturates")]
    let whole = seconds as u64;
    let (hours, minutes, seconds) = (whole / 3600, whole / 60 % 60, whole % 60);
    match (hours, minutes) {
        (0, 0) => format!("{seconds} s"),
        (0, _) => format!("{minutes} min {seconds} s"),
        _ => format!("{} h {minutes} min", count(hours)),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn numbers_are_easy_to_read() {
        assert_eq!([0, 999, 1000, 12_345_678].map(count), ["0", "999", "1 000", "12 345 678"]);
        assert_eq!(count(123_456_789), "123.5 M");
        assert_eq!([4.9, 61.0, 7322.0].map(duration), ["4 s", "1 min 1 s", "2 h 2 min"]);
        assert_eq!([f64::NAN, -1.0].map(duration), ["0 s", "0 s"]);
        assert_eq!([fixed_or_dash(None, 1), whole(None), whole(Some(1234.6))], ["-", "-", "1 235"]);
    }

    #[test]
    fn long_texts_are_shortened_at_either_end() {
        assert_eq!([fit("rotor", 5), fit("rotors", 5), fit("rotor", 1)], ["rotor", "roto…", "…"]);
        assert_eq!([fit_end("rotor", 5), fit_end("rotors", 5)], ["rotor", "…tors"]);
        assert_eq!([fit("a", 0), fit_end("a", 0)], ["", ""]);
        // Letters that are two columns wide never stand out.
        for room in 0..12 {
            for text in ["無人機のロータ", "e\u{301}e\u{301}e\u{301}e\u{301}e\u{301}e\u{301}"]
            {
                assert!(width(&fit(text, room)) <= room && width(&fit_end(text, room)) <= room);
            }
        }
        assert_eq!([fit("無人機", 4), fit_end("無人機", 4)], ["無…", "…機"]);
    }

    #[test]
    fn a_huge_text_takes_no_time() {
        let started = std::time::Instant::now();
        for text in ["a".repeat(10_000_000), "\u{301}".repeat(5_000_000)] {
            assert!(width(&fit(&text, 40)) <= 40 && width(&fit_end(&text, 40)) <= 40);
        }
        assert!(started.elapsed().as_secs() < 5);
    }

    #[test]
    fn a_message_is_broken_between_words() {
        assert_eq!(wrap("one two three", 7, 9), ["one two", "three"]);
        assert_eq!(wrap("one\ntwo", 7, 9), ["one", "two"]);
        assert_eq!(wrap("one twothreefour", 7, 9), ["one", "twothr…"]);
        assert_eq!(wrap("one two three four", 7, 2), ["one two", "three …"]);
        assert_eq!(wrap("", 7, 2), Vec::<String>::new());
        for room in 0..9 {
            for line in wrap("無人機 rotor 無人機のロータ x", room, 3) {
                assert!(width(&line) <= room, "{line:?} in {room}");
            }
        }
    }
}
