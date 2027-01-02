//! Mistakes and warnings, with their place in a file.

use std::collections::HashMap;
use std::error::Error;
use std::fmt::{self, Display, Formatter};
use std::sync::Arc;

use crate::document::Element;

/// A place in a file.
#[derive(Clone, Debug, PartialEq, Eq, Hash)]
pub struct Place {
    /// The path of the file as it was opened, or empty for a text without a file.
    pub file: Arc<str>,
    /// The line, from 1. Zero if the message is about the whole file.
    pub line: u32,
    /// The character in the line, from 1.
    pub column: u32,
}

impl Place {
    /// The file as a whole.
    #[must_use]
    pub fn whole_file(file: &str) -> Self {
        Self { file: file.into(), line: 0, column: 0 }
    }

    /// The first character of a file.
    #[must_use]
    pub fn start_of(file: &str) -> Self {
        Self { file: file.into(), line: 1, column: 1 }
    }
}

/// `file:line:column`, which editors and terminals turn into a link.
impl Display for Place {
    fn fmt(&self, f: &mut Formatter<'_>) -> fmt::Result {
        let Self { file, line, column } = self;
        let file = if file.is_empty() { "<text>" } else { file };
        if *line == 0 { write!(f, "{file}") } else { write!(f, "{file}:{line}:{column}") }
    }
}

/// How bad something is.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum Severity {
    /// The model loads, but something in the file has no effect. An error in
    /// strict mode.
    Warning,
    /// The file is wrong, and there is no model.
    Error,
}

/// One mistake or warning.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Message {
    /// How bad it is.
    pub severity: Severity,
    /// Where it is.
    pub place: Place,
    /// The name of the element, empty if the message is about none.
    pub element: String,
    /// What is wrong.
    pub text: String,
    /// What was probably meant instead.
    pub suggestion: Option<String>,
}

impl Message {
    /// A mistake at a place that belongs to no element.
    #[must_use]
    pub fn error(place: Place, text: impl Into<String>) -> Self {
        Self {
            severity: Severity::Error,
            place,
            element: String::new(),
            text: text.into(),
            suggestion: None,
        }
    }

    /// The same, about this element.
    #[must_use]
    pub fn about(mut self, element: &str) -> Self {
        element.clone_into(&mut self.element);
        self
    }

    /// The same as a warning.
    #[must_use]
    pub fn as_warning(mut self) -> Self {
        self.severity = Severity::Warning;
        self
    }

    /// The same with a suggestion, if there is one.
    #[must_use]
    pub fn suggesting(mut self, suggestion: Option<&str>) -> Self {
        self.suggestion = suggestion.map(str::to_owned);
        self
    }
}

impl Display for Message {
    fn fmt(&self, f: &mut Formatter<'_>) -> fmt::Result {
        let severity = match self.severity {
            Severity::Warning => "warning",
            Severity::Error => "error",
        };
        write!(f, "{}: {severity}: ", self.place)?;
        if !self.element.is_empty() {
            write!(f, "<{}>: ", self.element)?;
        }
        f.write_str(&self.text)?;
        match &self.suggestion {
            Some(suggestion) => write!(f, "; did you mean '{suggestion}'?"),
            None => Ok(()),
        }
    }
}

/// How many pairs of letters may be compared to find suggestions. Each wrong name
/// is compared with all names, and a small file can have very many of both.
const SUGGESTION_WORK: usize = 100_000_000;

/// How many mistakes, and how many warnings, there may be at one place. Copies of
/// an element can have any number, each with another name.
const AT_ONE_PLACE: usize = 100;

/// The names of elements in a file, each after the one in the description.
pub(crate) type OtherNames = &'static [(&'static str, &'static str)];

/// All mistakes and warnings of a model, in the order of the files and lines.
///
/// The same text at the same place is kept once: the values of a default class,
/// for example, are read again for every element that uses it. After a hundred
/// messages at one place, one more says that there are others.
#[derive(Clone, Debug, Default)]
pub struct Report {
    messages: Vec<Message>,
    /// The messages at each place, to find those that are there already.
    by_place: HashMap<Place, Vec<usize>>,
    errors: usize,
    /// The pairs of letters that were compared, see [`SUGGESTION_WORK`].
    compared: usize,
    /// Files whose elements were given other names on the way, and the number of
    /// messages before that.
    renamed: Vec<(Arc<str>, usize, OtherNames)>,
}

impl Report {
    /// Everything that was found.
    #[must_use]
    pub fn messages(&self) -> &[Message] {
        &self.messages
    }

    /// Whether nothing was found.
    #[must_use]
    pub fn is_empty(&self) -> bool {
        self.messages.is_empty()
    }

    /// Whether there is an error, not only warnings.
    #[must_use]
    pub fn has_errors(&self) -> bool {
        self.errors > 0
    }

    /// How many errors there are.
    pub(crate) fn errors(&self) -> usize {
        self.errors
    }

    /// Adds a message.
    pub(crate) fn add(&mut self, mut message: Message) {
        let here = self.by_place.entry(message.place.clone()).or_default();
        let mut alike = 0;
        for &index in &*here {
            let other = &mut self.messages[index];
            if other.text == message.text {
                // A file can be needed twice, and only once for something that matters.
                if message.severity == Severity::Error && other.severity == Severity::Warning {
                    other.severity = Severity::Error;
                    self.errors += 1;
                }
                return;
            }
            alike += usize::from(other.severity == message.severity);
        }
        self.errors += usize::from(message.severity == Severity::Error);
        if alike > AT_ONE_PLACE {
            return;
        }
        if alike == AT_ONE_PLACE {
            message.text = "there are more messages like these at this place".into();
            message.suggestion = None;
        }
        here.push(self.messages.len());
        self.messages.push(message);
    }

    /// Adds a mistake in an element.
    pub(crate) fn error(&mut self, element: Element<'_>, text: impl Into<String>) {
        self.add(Message::error(element.place().clone(), text).about(element.name()));
    }

    /// Adds a mistake in an attribute, or in the element if it has none of this
    /// name.
    pub(crate) fn error_at(
        &mut self,
        element: Element<'_>,
        attribute: &str,
        text: impl Into<String>,
    ) {
        let place = element.attribute(attribute).map_or(element.place(), |found| &found.place);
        self.add(Message::error(place.clone(), text).about(element.name()));
    }

    /// Adds a warning about an element.
    pub(crate) fn warn(&mut self, element: Element<'_>, text: impl Into<String>) {
        let message = Message::error(element.place().clone(), text).about(element.name());
        self.add(message.as_warning());
    }

    /// Adds a warning about an attribute, or about the element if it does not have
    /// it itself.
    pub(crate) fn warn_at(
        &mut self,
        element: Element<'_>,
        attribute: &str,
        text: impl Into<String>,
    ) {
        let place = element.attribute(attribute).map_or(element.place(), |found| &found.place);
        self.add(Message::error(place.clone(), text).about(element.name()).as_warning());
    }

    /// Adds a mistake in an attribute that has `name`, which is none of `names`.
    pub(crate) fn unknown<'n>(
        &mut self,
        element: Element<'_>,
        attribute: &str,
        name: &str,
        names: impl IntoIterator<Item = &'n str>,
        text: impl Into<String>,
    ) {
        let suggestion = self.suggest(name, names);
        let place = element.attribute(attribute).map_or(element.place(), |found| &found.place);
        let message = Message::error(place.clone(), text).about(element.name());
        self.add(message.suggesting(suggestion));
    }

    /// Says that from now on the elements of a file have other names in messages
    /// than in the file.
    pub(crate) fn rename(&mut self, file: &Arc<str>, names: OtherNames) {
        self.renamed.push((Arc::clone(file), self.messages.len(), names));
    }

    /// The name that `name` was probably meant to be.
    pub(crate) fn suggest<'n>(
        &mut self,
        name: &str,
        names: impl IntoIterator<Item = &'n str>,
    ) -> Option<&'n str> {
        nearest(name, names, &mut self.compared)
    }

    /// The report if loading may go on, or an error. In strict mode every
    /// warning becomes an error.
    pub(crate) fn finish(mut self, strict: bool) -> Result<Self, LoadError> {
        // The first time counts if a file was read twice.
        let renamed = self.renamed.drain(..).rev();
        let renamed: HashMap<_, _> =
            renamed.map(|(file, start, names)| (file, (start, names))).collect();
        for (index, message) in self.messages.iter_mut().enumerate() {
            if let Some((start, names)) = renamed.get(&message.place.file)
                && index >= *start
                && let Some((_, name)) = names.iter().find(|(old, _)| *old == message.element)
            {
                (*name).clone_into(&mut message.element);
            }
        }
        // Loading looks at a file several times, and finds something each time.
        let mut files = HashMap::new();
        for message in &self.messages {
            let next = files.len();
            files.entry(message.place.file.clone()).or_insert(next);
        }
        self.messages
            .sort_by_key(|Message { place, .. }| (files[&place.file], place.line, place.column));
        self.by_place.clear();
        if strict {
            for message in &mut self.messages {
                message.severity = Severity::Error;
            }
            self.errors = self.messages.len();
        }
        if self.has_errors() { Err(LoadError { report: self }) } else { Ok(self) }
    }
}

/// One message in each line.
impl Display for Report {
    fn fmt(&self, f: &mut Formatter<'_>) -> fmt::Result {
        for (index, message) in self.messages.iter().enumerate() {
            let separator = if index == 0 { "" } else { "\n" };
            write!(f, "{separator}{message}")?;
        }
        Ok(())
    }
}

/// A file that cannot be loaded, with everything that is wrong with it.
#[derive(Clone, Debug)]
pub struct LoadError {
    /// All mistakes, and the warnings that were found on the way.
    pub report: Report,
}

impl Display for LoadError {
    fn fmt(&self, f: &mut Formatter<'_>) -> fmt::Result {
        self.report.fmt(f)
    }
}

impl Error for LoadError {}

/// Longer names are not compared: the work grows with the square of the length.
const LONGEST_NAME: usize = 64;

/// The most similar name, if one is similar enough to be a typing mistake. The
/// order of the names does not matter. `compared` counts the work, and there is no
/// answer if it becomes too much.
fn nearest<'n>(
    name: &str,
    names: impl IntoIterator<Item = &'n str>,
    compared: &mut usize,
) -> Option<&'n str> {
    // Capital letters do not count as a change.
    let letters = |name: &str| name.chars().flat_map(char::to_lowercase).collect::<Vec<_>>();
    let wanted: Vec<char> = letters(&name.chars().take(LONGEST_NAME + 1).collect::<String>());
    if wanted.len() > LONGEST_NAME {
        return None;
    }
    // One mistake in short names, more in longer ones.
    let most = (wanted.len() / 3).max(1);
    let mut best = None;
    for other in names {
        // Looking at a name costs about as much as some comparisons.
        *compared = compared.saturating_add(20);
        if *compared > SUGGESTION_WORK {
            return None;
        }
        // It has at most four bytes for each letter.
        if other.is_empty() || other.len() > 4 * LONGEST_NAME {
            continue;
        }
        let letters = letters(other);
        if letters.len().abs_diff(wanted.len()) > most {
            continue;
        }
        *compared = compared.saturating_add(letters.len() * wanted.len());
        let distance = changes(&wanted, &letters);
        if distance <= most
            && distance < letters.len()
            && best.is_none_or(|best| (distance, other) < best)
        {
            best = Some((distance, other));
        }
    }
    best.map(|(_, other)| other)
}

/// How many letters must be changed, added, removed or swapped with their
/// neighbour.
fn changes(a: &[char], b: &[char]) -> usize {
    let mut before_last = vec![0; b.len() + 1];
    let mut last: Vec<usize> = (0..=b.len()).collect();
    for i in 1..=a.len() {
        let mut row = vec![i; b.len() + 1];
        for j in 1..=b.len() {
            let replaced = last[j - 1] + usize::from(a[i - 1] != b[j - 1]);
            row[j] = replaced.min(last[j] + 1).min(row[j - 1] + 1);
            if i > 1 && j > 1 && a[i - 1] == b[j - 2] && a[i - 2] == b[j - 1] {
                row[j] = row[j].min(before_last[j - 2] + 1);
            }
        }
        before_last = std::mem::replace(&mut last, row);
    }
    last[b.len()]
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn typing_mistakes_find_the_name_that_was_meant() {
        let names = ["damping", "stiffness", "pos", "ref", "front_left", "front_right"];
        for (typed, meant) in [
            ("dampnig", Some("damping")),
            ("Damping", Some("damping")),
            ("stifness", Some("stiffness")),
            ("po", Some("pos")),
            ("fronr_left", Some("front_left")),
            ("colour", None),
            ("x", None),
            ("", None),
        ] {
            assert_eq!(nearest(typed, names, &mut 0), meant, "{typed}");
        }
        assert_eq!(nearest(&"a".repeat(100_000), names, &mut 0), None);
        assert_eq!(nearest("dampnig", names, &mut SUGGESTION_WORK.clone()), None);
        // The order does not matter.
        for names in [["ab", "ac"], ["ac", "ab"]] {
            assert_eq!(nearest("ax", names, &mut 0), Some("ab"));
        }
    }

    #[test]
    fn one_place_has_a_limited_number_of_messages() {
        let mut report = Report::default();
        for number in 0..1000 {
            let message = Message::error(Place::start_of("a"), format!("{number}"));
            report.add(message.clone().as_warning());
        }
        assert_eq!((report.messages().len(), report.has_errors()), (AT_ONE_PLACE + 1, false));
        assert!(report.to_string().ends_with("there are more messages like these at this place"));
        // The warnings do not hide a mistake.
        report.add(Message::error(Place::start_of("a"), "wrong"));
        assert_eq!((report.messages().len(), report.errors()), (AT_ONE_PLACE + 2, 1));
    }

    #[test]
    fn a_warning_that_comes_again_as_an_error_is_one() {
        let mut report = Report::default();
        let message = Message::error(Place::start_of("a"), "wrong");
        report.add(message.clone().as_warning());
        report.add(message.clone());
        report.add(message.as_warning());
        assert_eq!((report.messages().len(), report.errors()), (1, 1));
        assert_eq!(report.messages()[0].severity, Severity::Error);
    }

    #[test]
    fn a_message_names_place_element_and_suggestion() {
        let place = Place { file: "a.xml".into(), line: 3, column: 7 };
        let message = Message::error(place, "unknown").about("joint").suggesting(Some("pos"));
        let text = "a.xml:3:7: error: <joint>: unknown; did you mean 'pos'?";
        assert_eq!(message.to_string(), text);
        let whole = Message::error(Place::whole_file("a.xml"), "is empty").as_warning();
        assert_eq!(whole.to_string(), "a.xml: warning: is empty");
    }
}
