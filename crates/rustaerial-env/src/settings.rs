//! Settings of a task and its terms: how they are written, and how they are read with
//! messages that help.

use std::collections::BTreeMap;
use std::fmt::{self, Display, Formatter};

use serde::{Deserialize, Serialize, Serializer};

use crate::EnvError;

/// The value of a setting, as TOML, JSON and Python have them.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(untagged)]
pub enum Value {
    /// Yes or no.
    Flag(bool),
    /// Any number.
    Number(#[serde(serialize_with = "write_number")] f64),
    /// A text.
    Text(String),
    /// Several values.
    List(Vec<Value>),
    /// Named values.
    Table(BTreeMap<String, Value>),
}

/// Whole numbers without a point, as a person would write them.
#[allow(clippy::trivially_copy_pass_by_ref, reason = "serde asks for it")]
fn write_number<S: Serializer>(number: &f64, serializer: S) -> Result<S::Ok, S::Error> {
    /// Up to here 64 bit has every whole number.
    const MOST: f64 = 9007199254740992.0;
    if number.fract() == 0.0 && number.abs() <= MOST {
        #[allow(clippy::cast_possible_truncation, reason = "it is whole and small enough")]
        serializer.serialize_i64(*number as i64)
    } else {
        serializer.serialize_f64(*number)
    }
}

/// As in JSON.
impl Display for Value {
    fn fmt(&self, f: &mut Formatter<'_>) -> fmt::Result {
        f.write_str(&serde_json::to_string(self).map_err(|_| fmt::Error)?)
    }
}

impl From<f64> for Value {
    fn from(number: f64) -> Self {
        Self::Number(number)
    }
}

impl From<bool> for Value {
    fn from(flag: bool) -> Self {
        Self::Flag(flag)
    }
}

impl From<&str> for Value {
    fn from(text: &str) -> Self {
        Self::Text(text.to_owned())
    }
}

impl<V: Into<Value>, const N: usize> From<[V; N]> for Value {
    fn from(values: [V; N]) -> Self {
        Self::List(values.into_iter().map(Into::into).collect())
    }
}

/// Reads the settings of one term, or of the task itself.
///
/// It remembers what was asked for, with the default where nothing was given. So the
/// defaults stand only where a term reads them, the complete settings can be printed, and
/// a setting that nobody asked for is found.
#[derive(Clone, Debug)]
pub struct Settings {
    place: String,
    given: BTreeMap<String, Value>,
    read: BTreeMap<String, Value>,
}

impl Settings {
    /// `place` says in messages whose settings these are, such as `reward 'closeness'`.
    #[must_use]
    pub fn new(place: impl Into<String>, given: BTreeMap<String, Value>) -> Self {
        Self { place: place.into(), given, read: BTreeMap::new() }
    }

    /// Whose settings these are, for messages.
    pub(crate) fn place(&self) -> &str {
        &self.place
    }

    /// Whether something was given for this setting.
    #[must_use]
    pub fn has(&self, name: &str) -> bool {
        self.given.contains_key(name)
    }

    /// An error about one of these settings.
    #[must_use]
    pub fn error(&self, problem: impl Into<String>) -> EnvError {
        EnvError::task(&self.place, problem)
    }

    /// Any value. Without a default it must be given. The functions below check more.
    ///
    /// # Errors
    ///
    /// When it is missing.
    pub fn value(&mut self, name: &str, default: Option<Value>) -> Result<Value, EnvError> {
        let value = match (self.given.get(name), default) {
            (Some(value), _) => value.clone(),
            (None, Some(default)) => default,
            (None, None) => {
                // Perhaps it is there, but mistyped.
                let others = self.given.keys().filter(|other| !self.read.contains_key(*other));
                return Err(match nearest(name, others.map(String::as_str)) {
                    Some(typed) => self.unknown(typed, Some(name)),
                    None => self.error(format!("'{name}' is missing")),
                });
            }
        };
        self.read.insert(name.to_owned(), value.clone());
        Ok(value)
    }

    /// Any finite number.
    ///
    /// # Errors
    ///
    /// When it is missing without a default, or something else.
    pub fn number(&mut self, name: &str, default: impl Into<Option<f64>>) -> Result<f64, EnvError> {
        self.checked(name, default.into(), "a number", |_| true)
    }

    /// A number above zero.
    ///
    /// # Errors
    ///
    /// As [`number`](Self::number).
    pub fn positive(
        &mut self,
        name: &str,
        default: impl Into<Option<f64>>,
    ) -> Result<f64, EnvError> {
        self.checked(name, default.into(), "a number above 0", |number| number > 0.0)
    }

    /// A number between two others, or one of them.
    ///
    /// # Errors
    ///
    /// As [`number`](Self::number).
    pub fn within(
        &mut self,
        name: &str,
        default: impl Into<Option<f64>>,
        [low, high]: [f64; 2],
    ) -> Result<f64, EnvError> {
        let wanted = if high == f64::INFINITY {
            format!("a number of at least {low}")
        } else {
            format!("a number from {low} to {high}")
        };
        self.checked(name, default.into(), &wanted, |number| (low..=high).contains(&number))
    }

    /// A whole number between two others, or one of them.
    ///
    /// # Errors
    ///
    /// As [`number`](Self::number).
    pub fn whole(
        &mut self,
        name: &str,
        default: impl Into<Option<u32>>,
        [low, high]: [u32; 2],
    ) -> Result<u32, EnvError> {
        let default = default.into().map(f64::from);
        let wanted = format!("a whole number from {low} to {high}");
        let is_right = |number: f64| {
            number.fract() == 0.0 && (f64::from(low)..=f64::from(high)).contains(&number)
        };
        let number = self.checked(name, default, &wanted, is_right)?;
        #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss, reason = "checked")]
        Ok(number as u32)
    }

    /// Replaces a value that was read by a more complete one, for the printed task.
    pub(crate) fn complete(&mut self, name: &str, value: Value) {
        self.read.insert(name.to_owned(), value);
    }

    fn checked(
        &mut self,
        name: &str,
        default: Option<f64>,
        wanted: &str,
        is_right: impl Fn(f64) -> bool,
    ) -> Result<f64, EnvError> {
        match self.value(name, default.map(Value::Number))? {
            Value::Number(number) if number.is_finite() && is_right(number) => Ok(number),
            other => Err(self.wrong(name, wanted, &other, default.map(Value::Number))),
        }
    }

    /// This many finite numbers.
    ///
    /// # Errors
    ///
    /// As [`number`](Self::number).
    pub fn numbers<const N: usize>(
        &mut self,
        name: &str,
        default: impl Into<Option<[f64; N]>>,
    ) -> Result<[f64; N], EnvError> {
        let default = default.into().map(Value::from);
        let value = self.value(name, default.clone())?;
        let number = |value: &Value| match value {
            Value::Number(number) if number.is_finite() => Some(*number),
            _ => None,
        };
        let numbers = match &value {
            Value::List(list) => list.iter().map(number).collect::<Option<Vec<f64>>>(),
            _ => None,
        };
        numbers
            .and_then(|numbers| numbers.try_into().ok())
            .ok_or_else(|| self.wrong(name, &format!("a list of {N} numbers"), &value, default))
    }

    /// Yes or no.
    ///
    /// # Errors
    ///
    /// As [`number`](Self::number).
    pub fn flag(&mut self, name: &str, default: impl Into<Option<bool>>) -> Result<bool, EnvError> {
        let default = default.into().map(Value::Flag);
        match self.value(name, default.clone())? {
            Value::Flag(flag) => Ok(flag),
            other => Err(self.wrong(name, "true or false", &other, default)),
        }
    }

    /// A text.
    ///
    /// # Errors
    ///
    /// As [`number`](Self::number).
    pub fn text(&mut self, name: &str, default: Option<&str>) -> Result<String, EnvError> {
        let default = default.map(Value::from);
        match self.value(name, default.clone())? {
            Value::Text(text) => Ok(text),
            other => Err(self.wrong(name, "a text", &other, default)),
        }
    }

    /// One of several words. Gives its place in the list.
    ///
    /// # Errors
    ///
    /// As [`number`](Self::number).
    pub fn choice(
        &mut self,
        name: &str,
        default: Option<&str>,
        words: &[&str],
    ) -> Result<usize, EnvError> {
        let text = self.text(name, default)?;
        words.iter().position(|word| *word == text).ok_or_else(|| {
            self.error(format!("there is no {name} '{text}'{}", suggestion(&text, words)))
        })
    }

    /// An error about a value that is something else than what was wanted.
    #[must_use]
    pub fn wrong(
        &self,
        name: &str,
        wanted: &str,
        found: &Value,
        default: Option<Value>,
    ) -> EnvError {
        let hint = default.map_or(String::new(), |value| format!("; the default is {value}"));
        self.error(format!("'{name}' must be {wanted}, not {found}{hint}"))
    }

    /// All settings that were asked for, with their values.
    ///
    /// # Errors
    ///
    /// When something was given that nobody asked for.
    pub fn finish(self) -> Result<BTreeMap<String, Value>, EnvError> {
        match self.given.keys().find(|name| !self.read.contains_key(*name)) {
            Some(name) => {
                let unread = self.read.keys().filter(|other| !self.given.contains_key(*other));
                Err(self.unknown(name, nearest(name, unread.map(String::as_str))))
            }
            None => Ok(self.read),
        }
    }

    fn unknown(&self, name: &str, meant: Option<&str>) -> EnvError {
        let known: Vec<&str> = self.read.keys().map(String::as_str).collect();
        let hint = match meant {
            Some(meant) => format!("; did you mean '{meant}'?"),
            None if known.is_empty() => "; it has none".to_owned(),
            None => format!("; it has {}", known.join(", ")),
        };
        self.error(format!("unknown setting '{name}'{hint}"))
    }
}

/// The end of a message about a word that is not in a list.
pub(crate) fn suggestion(word: &str, words: &[&str]) -> String {
    match nearest(word, words.iter().copied()) {
        Some(meant) => format!("; did you mean '{meant}'?"),
        None if words.is_empty() => "; there are none".to_owned(),
        None => format!("; there is {}", words.join(", ")),
    }
}

/// The word that is most like a mistyped one, if one is similar enough.
fn nearest<'a>(word: &str, others: impl Iterator<Item = &'a str>) -> Option<&'a str> {
    /// Longer ones are no typing mistakes, and take long to compare.
    const LONGEST: usize = 100;
    if word.len() > LONGEST {
        return None;
    }
    let most = (word.chars().count() / 3).max(1);
    others
        .filter(|other| other.len() <= LONGEST)
        .map(|other| (changes(word, other), other))
        .filter(|(changes, _)| *changes <= most)
        .min_by_key(|(changes, _)| *changes)
        .map(|(_, other)| other)
}

/// How many letters must be changed, added, removed, or swapped with the next one (the
/// optimal string alignment distance, after F. J. Damerau, 1964).
fn changes(a: &str, b: &str) -> usize {
    let (a, b): (Vec<char>, Vec<char>) = (a.chars().collect(), b.chars().collect());
    // The distances of all beginnings of `a` from three beginnings of `b`.
    let mut before = vec![0; a.len() + 1];
    let mut last: Vec<usize> = (0..=a.len()).collect();
    for j in 1..=b.len() {
        let mut row = vec![j; a.len() + 1];
        for i in 1..=a.len() {
            let replaced = last[i - 1] + usize::from(a[i - 1] != b[j - 1]);
            row[i] = replaced.min(last[i] + 1).min(row[i - 1] + 1);
            if i > 1 && j > 1 && a[i - 1] == b[j - 2] && a[i - 2] == b[j - 1] {
                row[i] = row[i].min(before[i - 2] + 1);
            }
        }
        before = std::mem::replace(&mut last, row);
    }
    last[a.len()]
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn mistyped_words_find_the_right_one() {
        for (a, b, expected) in [
            ("", "", 0),
            ("", "abc", 3),
            ("abc", "", 3),
            ("width", "width", 0),
            ("widht", "width", 1),
            ("widht", "weight", 2),
            ("kitten", "sitting", 3),
        ] {
            assert_eq!(changes(a, b), expected, "{a} {b}");
        }
        let words = ["weight", "width", "target"];
        assert_eq!(nearest("widht", words.into_iter()), Some("width"));
        assert_eq!(nearest("height", words.into_iter()), Some("weight"));
        assert_eq!(nearest("colour", words.into_iter()), None);
        assert_eq!(nearest(&"x".repeat(100_000), words.into_iter()), None);
    }
}
