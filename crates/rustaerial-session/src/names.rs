//! Paths of values: how the names in a model become parts of a path, and how a path
//! is compared with others.

use std::fmt::Write;

/// The part of a path for an element with this name. An element without a name gets
/// its number, as `@0`.
///
/// Names can hold anything, so letters that mean something in a path are written as
/// in web addresses: `/` as `%2F`. No two elements of a kind get the same part.
pub(crate) fn segment(name: &str, number: usize) -> String {
    if name.is_empty() {
        return format!("@{number}");
    }
    let mut segment = String::with_capacity(name.len());
    for (index, letter) in name.char_indices() {
        let is_special = matches!(letter, '/' | '%' | '*') || (letter == '@' && index == 0);
        if is_special || letter.is_control() {
            for byte in letter.to_string().bytes() {
                // Writing into a text cannot fail.
                let _ = write!(segment, "%{byte:02X}");
            }
        } else {
            segment.push(letter);
        }
    }
    segment
}

/// Whether a path is chosen by a pattern: if the pattern is the path, or the
/// beginning of it up to a `/`. A `*` stands for any letters within one part.
pub(crate) fn is_chosen(pattern: &str, path: &str) -> bool {
    let mut parts = path.split('/');
    pattern.split('/').all(|pattern| parts.next().is_some_and(|part| matches(pattern, part)))
}

fn matches(pattern: &str, text: &str) -> bool {
    let Some((first, rest)) = pattern.split_once('*') else { return pattern == text };
    let Some(mut text) = text.strip_prefix(first) else { return false };
    // Taking the first place that fits is enough for all but the last piece.
    let mut pieces: Vec<&str> = rest.split('*').collect();
    let last = pieces.pop().unwrap_or_default();
    for piece in pieces {
        let Some(at) = text.find(piece) else { return false };
        text = &text[at + piece.len()..];
    }
    text.ends_with(last)
}

/// The path that is most like a mistyped one, if one is similar enough.
pub(crate) fn nearest<'a>(path: &str, others: impl Iterator<Item = &'a str>) -> Option<&'a str> {
    /// Longer ones are no typing mistakes, and take long to compare.
    const LONGEST: usize = 200;
    /// A model can have very many values.
    const MOST: usize = 20_000;
    let wanted: Vec<char> = path.chars().take(LONGEST + 1).collect();
    if wanted.len() > LONGEST {
        return None;
    }
    let most = (wanted.len() / 4).max(1);
    others
        .take(MOST)
        .filter(|other| other.len() <= LONGEST)
        .map(|other| (changes(&wanted, other), other))
        .filter(|(changes, _)| *changes <= most)
        .min_by_key(|(changes, _)| *changes)
        .map(|(_, other)| other)
}

/// How many letters must be changed, added or removed (V. Levenshtein, 1965).
fn changes(a: &[char], b: &str) -> usize {
    let mut row: Vec<usize> = (0..=a.len()).collect();
    for (line, letter) in b.chars().enumerate() {
        let mut diagonal = std::mem::replace(&mut row[0], line + 1);
        for (index, other) in a.iter().enumerate() {
            let replaced = diagonal + usize::from(letter != *other);
            diagonal = row[index + 1];
            row[index + 1] = replaced.min(diagonal + 1).min(row[index] + 1);
        }
    }
    row[a.len()]
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn every_name_has_its_own_part_of_a_path() {
        let names = ["a/b", "a%2Fb", "", "@0", "%", "a b", "é", "a\nb", "x*", "a@0"];
        let parts = names.map(|name| segment(name, 0));
        let expected =
            ["a%2Fb", "a%252Fb", "@0", "%400", "%25", "a b", "é", "a%0Ab", "x%2A", "a@0"];
        assert_eq!(parts, expected);
    }

    #[test]
    fn patterns_choose_by_parts() {
        for (pattern, path, chosen) in [
            ("rotor/a/speed", "rotor/a/speed", true),
            ("rotor/a", "rotor/a/speed", true),
            ("rotor", "rotor/a/speed", true),
            ("rotor/*/speed", "rotor/a/speed", true),
            ("rotor/*_left/speed", "rotor/rear_left/speed", true),
            ("rotor/*_left/speed", "rotor/rear_right/speed", false),
            ("*/a*c*e", "x/abcde", true),
            ("*/a*c*e", "x/abde", false),
            ("a*a", "a", false),
            ("rot", "rotor/a/speed", false),
            ("rotor/a/speed/x", "rotor/a/speed", false),
            ("", "rotor", false),
            ("*", "rotor", true),
        ] {
            assert_eq!(is_chosen(pattern, path), chosen, "{pattern} {path}");
        }
    }

    #[test]
    fn a_mistyped_path_finds_the_right_one() {
        let paths = ["rotor/front_left/speed", "body/chassis/mass", "air/wind"];
        let find = |path| nearest(path, paths.into_iter());
        assert_eq!(find("body/chasis/mass"), Some("body/chassis/mass"));
        assert_eq!(find("air/wnid"), Some("air/wind"));
        assert_eq!(find("altitude"), None);
        assert_eq!(find(&"x".repeat(100_000)), None);
    }
}
