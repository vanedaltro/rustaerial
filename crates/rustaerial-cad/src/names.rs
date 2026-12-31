//! Names that can stand in a model and in the name of a file.

use std::collections::{HashMap, HashSet};

/// The most characters of a name. Files can have names of any length.
const LONGEST: usize = 80;

/// Gives every name only once.
#[derive(Default)]
pub(crate) struct Names {
    taken: HashSet<String>,
    /// The last number behind a name, so that many copies do not take for ever.
    last: HashMap<String, usize>,
}

impl Names {
    /// The name itself, or with a number behind `mark` if it is taken.
    pub fn once(&mut self, name: &str, mark: &str) -> String {
        if self.taken.insert(name.to_owned()) {
            return name.to_owned();
        }
        let number = self.last.entry(name.to_owned()).or_insert(1);
        loop {
            *number += 1;
            let own = format!("{name}{mark}{number}");
            if self.taken.insert(own.clone()) {
                return own;
            }
        }
    }
}

/// A number of things, with an `s` for all numbers but one.
pub(crate) fn count(number: usize, thing: &str) -> String {
    format!("{number} {thing}{}", if number == 1 { "" } else { "s" })
}

/// Text from a file for a message: on one line and not too long.
pub(crate) fn shown(text: &str) -> String {
    let words = text.split(|c: char| c.is_whitespace() || c.is_control());
    let words = words.filter(|word| !word.is_empty()).flat_map(|word| [" ", word]).skip(1);
    words.flat_map(str::chars).take(LONGEST).collect()
}

/// A name of a part from the text in a file. `/` separates the parts of a path, so it cannot
/// stay.
pub(crate) fn of_part(text: &str, otherwise: &str) -> String {
    let name = shown(text).replace(['/', '\\'], "-");
    if name.is_empty() { otherwise.to_owned() } else { name }
}

/// A name in a model, which then needs no escapes in XML: letters and digits of all
/// languages, `-`, `.` and `_`.
pub(crate) fn in_model(text: &str, otherwise: &str) -> String {
    let plain = |c: char| if c.is_alphanumeric() || "-.".contains(c) { c } else { '_' };
    let name: String = text.chars().take(LONGEST).map(plain).collect();
    let name = name.trim_matches(['_', '.', '-']);
    if name.is_empty() { otherwise.to_owned() } else { name.to_owned() }
}

/// The name of a file that all systems accept: small letters without accents, digits and
/// `_`.
pub(crate) fn of_file(text: &str, otherwise: &str) -> String {
    let plain = |c: char| if c.is_ascii_alphanumeric() { c.to_ascii_lowercase() } else { '_' };
    let name: String = in_model(text, otherwise).chars().take(40).map(plain).collect();
    let name = name.trim_matches('_');
    // Windows keeps these for devices, whatever ending they have.
    let is_device = ["con", "prn", "aux", "nul"].contains(&name)
        || (name.len() == 4 && (name.starts_with("com") || name.starts_with("lpt")));
    match name {
        "" => otherwise.to_owned(),
        _ if is_device => format!("{otherwise}_{name}"),
        _ => name.to_owned(),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn names_are_safe_and_differ() {
        assert_eq!(of_part(" arm\n left/2 ", "part"), "arm left-2");
        assert_eq!(of_part("\u{1}", "part"), "part");
        assert_eq!(shown(" ../my\tcolours.mtl"), "../my colours.mtl");
        assert_eq!(shown(&"n".repeat(1000)).len(), LONGEST);
        assert_eq!(in_model("Śmigło <1>&\"", "part"), "Śmigło__1");
        assert_eq!(of_file("Śmigło 1", "part"), "mig_o_1");
        assert_eq!(of_file("con", "part"), "part_con");
        assert_eq!(of_file("Leg", "part"), "leg");
        assert_eq!(of_file("...", "part"), "part");
        let mut names = Names::default();
        assert_eq!(
            ["a", "a", "a#2", "a"].map(|name| names.once(name, "#")),
            ["a", "a#2", "a#2#2", "a#3"]
        );
    }
}
